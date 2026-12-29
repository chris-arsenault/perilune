/**
 * Shared Block II AGC hardware I/O base class and channel-word encoding helpers.
 *
 * STRICT HARDWARE BOUNDARY:
 * Nothing in this module (or any subclass) ever reads or writes `cpu.memory.erasable`.
 * All communication with the onboard computer flows strictly through hardware counters
 * (`PIPAX/Y/Z`, `CDUX/Y/Z`, `P/Q/R_RHC`), external channels, DSKY keys, and interrupts.
 */

import { AgcAddr, toAgc15, type AgcCpu } from "../agc";
import type {
  AgcInterruptId,
  ControlMode,
  DskyKey,
  ImuState,
  ManualControlInput,
  TranslationInput,
  Vec3,
} from "../contracts";
import { radToCduWord } from "../fsw";
import { clamp } from "../physics";

/** Cockpit switches and controllers as currently set. */
export interface CockpitSwitches {
  controlMode: ControlMode;
  input: ManualControlInput;
  /** Translation hand controller. */
  translation: TranslationInput;
}

export const CENTRED: TranslationInput = [0, 0, 0];

export const NEUTRAL_INPUT: ManualControlInput = {
  pitchRateCmd: 0,
  rollRateCmd: 0,
  yawRateCmd: 0,
  throttleOverride: null,
  engineStop: false,
};

/** Decode a 7-bit signed two's-complement integer (`0..127` -> `-64..+63`). */
export function decodeSigned7(word: number): number {
  const v = word & 0x7f;
  return v >= 64 ? v - 128 : v;
}

/** Encode a 2-bit `ControlMode` discrete code (`0=PGNS_AUTO, 1=ATT_HOLD, 2=P66_ROD, 3=MANUAL_DIRECT`). */
export function encodeControlModeBits(mode: ControlMode): number {
  switch (mode) {
    case "PGNS_AUTO":
      return 0;
    case "PGNS_ATT_HOLD":
      return 1;
    case "P66_ROD":
      return 2;
    case "MANUAL_DIRECT":
      return 3;
  }
}

/**
 * Hardware-channel-only base interface shared across Block II AGC vehicle integrations
 * (LGC Luminary, CMC Colossus).
 */
export abstract class BaseAgcHardwareInterface {
  public switches: CockpitSwitches = {
    controlMode: "PGNS_AUTO",
    input: { ...NEUTRAL_INPUT },
    translation: CENTRED,
  };

  constructor(protected readonly cpu: AgcCpu) {}

  /** Reset cockpit switch state to a control mode with neutral manual stick inputs. */
  public resetSwitches(controlMode: ControlMode): void {
    this.switches = {
      controlMode,
      input: { ...NEUTRAL_INPUT },
      translation: CENTRED,
    };
  }

  /** Push PIPA pulse increments and quantized 15-bit IMU CDU gimbal angles to hardware counters. */
  protected pushImuCounters(imu: ImuState, pipaDeltaPulses: Vec3): void {
    this.cpu.pulseInputCounter(AgcAddr.PIPAX, pipaDeltaPulses[0]);
    this.cpu.pulseInputCounter(AgcAddr.PIPAY, pipaDeltaPulses[1]);
    this.cpu.pulseInputCounter(AgcAddr.PIPAZ, pipaDeltaPulses[2]);

    const [outerX, innerY, middleZ] = imu.gimbalAnglesRad;
    this.cpu.setInputCounter(AgcAddr.CDUX, radToCduWord(outerX));
    this.cpu.setInputCounter(AgcAddr.CDUY, radToCduWord(innerY));
    this.cpu.setInputCounter(AgcAddr.CDUZ, radToCduWord(middleZ));
  }

  /** Push Rotational Hand Controller (ACA/RHC) signed deflections (`[-1024..+1024]`) to hardware counters. */
  protected pushRhcCounters(
    rhc: {
      readonly pitchRateCmd: number;
      readonly rollRateCmd: number;
      readonly yawRateCmd: number;
    } = this.switches.input
  ): void {
    this.cpu.setInputCounter(
      AgcAddr.P_RHC,
      toAgc15(Math.round(clamp(rhc.rollRateCmd, -1, 1) * 1024))
    );
    this.cpu.setInputCounter(
      AgcAddr.Q_RHC,
      toAgc15(Math.round(clamp(rhc.pitchRateCmd, -1, 1) * 1024))
    );
    this.cpu.setInputCounter(
      AgcAddr.R_RHC,
      toAgc15(Math.round(clamp(rhc.yawRateCmd, -1, 1) * 1024))
    );
  }

  /** Encode the 2-bit control mode code for hardware discrete Channel `0o30`. */
  protected encodeControlModeBits(mode: ControlMode = this.switches.controlMode): number {
    return encodeControlModeBits(mode);
  }

  /**
   * Press a DSKY key and advance the CPU until `KEYRUPT1` (or `PRO` level hold) is serviced.
   * Returns the MCTs that took.
   */
  public pressDskyKey(key: DskyKey): number {
    const before = this.cpu.getCycles();
    this.cpu.pressDskyKey(key);
    if (key === "PRO") {
      // PRO is a level on Channel 0o32, not an interrupt: hold it long enough to be sampled
      for (let i = 0; i < 400; i++) {
        this.cpu.stepInstruction();
      }
      this.cpu.releaseDskyProceed();
    } else {
      // Long enough for an autopilot pass and the timer interrupts to go first
      this.runUntilServiced("KEYRUPT1", 2_000);
    }
    return this.cpu.getCycles() - before;
  }

  /** Step CPU instructions until the given hardware interrupt is no longer pending or active. */
  protected runUntilServiced(interrupt: AgcInterruptId, maxInstructions: number): void {
    for (let i = 0; i < maxInstructions; i++) {
      this.cpu.stepInstruction();
      if (!this.cpu.getPendingInterrupts().includes(interrupt) && !this.cpu.getRegisters().inrupt) {
        break;
      }
    }
  }
}
