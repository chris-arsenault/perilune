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
  type LandingRadarState,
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
import {
  BaseAgcHardwareInterface,
  decodeSigned7,
  NEUTRAL_INPUT,
  type CockpitSwitches,
} from "./agcInterfaceBase";

export { NEUTRAL_INPUT, type CockpitSwitches };

/** Hardware-counter inputs for Stage 4 Lunar Ascent & Rendezvous (`P12`/`P32..P35`, `N76`/`N81`). */
export interface AscentAgcSensorInputs {
  readonly horizVelMps: number;
  readonly radialVelMps: number;
  readonly altitudeM: number;
  readonly csmRangeM: number;
  readonly csmRangeRateMps: number;
  /** Value for N81 R3 in 0.1 units (maneuver ΔV in 0.1 m/s or CSM elevation in 0.1 deg). */
  readonly n81R3Tenths: number;
  readonly radarLocked: boolean;
  readonly desiredCduAnglesRad: Vec3;
}

export class AgcVehicleInterface extends BaseAgcHardwareInterface {
  private radar: LandingRadarState | null = null;
  private contactLight = false;

  constructor(cpu: AgcCpu) {
    super(cpu);
    // Channel 0o13 doubles as the Doppler axis strobe
    cpu.onChannelWrite((evt) => {
      if (evt.channel === AgcChannelIds.CHAN_RADAR_CTRL) {
        this.serviceRadarReadStrobe(evt.value);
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

  /**
   * Push Stage 4 Lunar Ascent & Rendezvous sensor telemetry strictly through Block II AGC
   * hardware input counters (`PIPAX/Y/Z`, `CDUX/Y/Z`, `CDU*CMD`, `OPTY`, `INLINK`, `ALTM`,
   * `RNRAD`, `RADARVEL`, `OPTX`) and external channels (`CHAN_RADAR_DATA`, `CHAN_MODE_FLAGS`).
   * Zero writes to AGC erasable software memory!
   */
  public pushAscentSensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    ascent: AscentAgcSensorInputs
  ): void {
    // 1. IMU PIPA pulses & CDU gimbal angles
    this.pushImuCounters(vehicle.imu, pipaDeltaPulses);

    // 2. Hardware CDU command counters (0o51..0o53) mirrored by LGC P12/P32-P35 into DAPEXEC
    this.cpu.setInputCounter(AgcAddr.CDUXCMD, radToCduWord(ascent.desiredCduAnglesRad[0]));
    this.cpu.setInputCounter(AgcAddr.CDUYCMD, radToCduWord(ascent.desiredCduAnglesRad[1]));
    this.cpu.setInputCounter(AgcAddr.CDUZCMD, radToCduWord(ascent.desiredCduAnglesRad[2]));

    // 3. V16 N76 Ascent counters: OPTY = V_horiz (m/s), INLINK = H_dot (0.1 m/s), ALTM = Alt (10 m)
    this.cpu.setInputCounter(
      AgcAddr.OPTY,
      toAgc15(Math.round(clamp(ascent.horizVelMps, -16_383, 16_383)))
    );
    this.cpu.setInputCounter(
      AgcAddr.INLINK,
      toAgc15(Math.round(clamp(ascent.radialVelMps * 10, -16_383, 16_383)))
    );
    this.cpu.setInputCounter(
      AgcAddr.ALTM,
      toAgc15(Math.round(clamp(ascent.altitudeM / 10, 0, 16_383)))
    );

    // 4. V16 N81 Rendezvous counters: RNRAD = Range (100 m), RADARVEL = Range Rate (0.1 m/s), OPTX = dV/Elev (0.1)
    this.cpu.setInputCounter(
      AgcAddr.RNRAD,
      toAgc15(Math.round(clamp(ascent.csmRangeM / 100, 0, 16_383)))
    );
    this.cpu.setInputCounter(
      AgcAddr.RADARVEL,
      toAgc15(Math.round(clamp(ascent.csmRangeRateMps * 10, -16_383, 16_383)))
    );
    this.cpu.setInputCounter(
      AgcAddr.OPTX,
      toAgc15(Math.round(clamp(ascent.n81R3Tenths, -16_383, 16_383)))
    );

    // 5. Rendezvous Radar lock discretes on Channel 0o33 (active-low: 0 = locked, 1 = unlocked)
    this.radar = null;
    let radarDataWord = 0o77777;
    if (ascent.radarLocked) {
      radarDataWord &= ~(RADAR_DATA_BITS.RANGE_GOOD | RADAR_DATA_BITS.VEL_GOOD);
    }
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, radarDataWord);

    // 6. Discrete mode flags & ACA hand controller counters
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
