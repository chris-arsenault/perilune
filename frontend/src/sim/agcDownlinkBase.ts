/**
 * Parameterized read-only Block II AGC downlink primitives shared across flight software
 * builds (`LUMINARY-099-PERILUNE`, `COLOSSUS-249-PERILUNE`, and future stages).
 *
 * Strictly read-only telemetry decoders: nothing here writes AGC memory or affects flight.
 */

import { fromAgc15, type AgcCpu } from "../agc";
import type {
  AgcRomImage,
  AgcWaitlistEntry,
  DapAxisPhasePlane,
  DapPhasePlaneState,
  DapPhasePoint,
} from "../contracts";
import { clamp } from "../physics";

// ---------------------------------------------------------------------------
// Parameterized Executive Load & Core-Set / VAC Monitor
// ---------------------------------------------------------------------------

export interface AgcExecutiveMonitorConfig {
  readonly idleCntAddr: number;
  readonly coreSetsAddr: number;
  readonly vacUsedAddr: number;
  readonly idleLoopMct: number;
  readonly limits: {
    readonly CORE_SETS: number;
    readonly VAC_AREAS: number;
  };
  /** Averaging window in MCTs (default `34_000` ~= 0.4 s). */
  readonly sampleWindowMcts?: number;
}

export interface AgcExecutiveSnapshot {
  readonly execLoadPct: number;
  readonly coreSetsUsed: number;
  readonly coreSetsMax: number;
  readonly vacUsed: number;
  readonly vacMax: number;
}

/** Measures AGC executive CPU load from how often the idle job gets to run. */
export class AgcExecutiveMonitor {
  private readonly sampleWindowMcts: number;
  private loadPct = 0;
  private lastIdleCount = 0;
  private idlePasses = 0;
  private mcts = 0;

  constructor(private readonly config: AgcExecutiveMonitorConfig) {
    this.sampleWindowMcts = config.sampleWindowMcts ?? 34_000;
  }

  public reset(cpu: AgcCpu): void {
    this.loadPct = 0;
    this.lastIdleCount = cpu.memory.erasable[this.config.idleCntAddr];
    this.idlePasses = 0;
    this.mcts = 0;
  }

  /** Account for `mcts` of machine time, stolen cycles included. Averages over `sampleWindowMcts`. */
  public record(cpu: AgcCpu, mcts: number): void {
    const count = cpu.memory.erasable[this.config.idleCntAddr];
    this.idlePasses += (count - this.lastIdleCount + 16_384) % 16_384;
    this.lastIdleCount = count;
    this.mcts += mcts;
    if (this.mcts >= this.sampleWindowMcts) {
      this.loadPct = clamp(
        100 * (1 - (this.idlePasses * this.config.idleLoopMct) / this.mcts),
        0,
        100
      );
      this.idlePasses = 0;
      this.mcts = 0;
    }
  }

  public read(cpu: AgcCpu): AgcExecutiveSnapshot {
    const e = cpu.memory.erasable;
    return {
      execLoadPct: this.loadPct,
      coreSetsUsed: clamp(fromAgc15(e[this.config.coreSetsAddr]), 0, this.config.limits.CORE_SETS),
      coreSetsMax: this.config.limits.CORE_SETS,
      vacUsed: clamp(fromAgc15(e[this.config.vacUsedAddr]), 0, this.config.limits.VAC_AREAS),
      vacMax: this.config.limits.VAC_AREAS,
    };
  }
}

// ---------------------------------------------------------------------------
// Parameterized 3-Axis DAP Phase-Plane Recorder
// ---------------------------------------------------------------------------

export interface AgcDapAxisAddresses {
  /** Where the attitude error is kept, or how to work it out from other cells. */
  readonly errAddr: number | ((erasable: AgcCpu["memory"]["erasable"]) => number);
  readonly rateAddr: number;
  readonly fireAddr: number;
}

export type AgcDapLimitsConfig =
  | {
      readonly kind: "dynamic";
      readonly deadbandAddr: number;
      readonly rateLimitAddr: number;
      readonly wideDeadbandAddr: number;
      readonly minImpulseAddr: number;
    }
  | {
      readonly kind: "static";
      readonly deadbandDeg: number | { readonly addr: number };
      readonly rateLimitDegPerSec: number;
      readonly wideDeadband?: boolean;
      readonly minImpulseMode?: boolean;
    };

export interface AgcDapRecorderConfig {
  readonly axes: {
    readonly pitch: AgcDapAxisAddresses;
    readonly roll: AgcDapAxisAddresses;
    readonly yaw: AgcDapAxisAddresses;
  };
  readonly cduLsbPerDeg: number;
  readonly rateLsbPerDps: number;
  /** Magnitude threshold strictly above which `fireAddr` counts as `+1` / `-1` firing. */
  readonly firingThreshold: number;
  readonly switchLinearSec: number;
  readonly switchQuadSec2PerDeg: number;
  readonly limits: AgcDapLimitsConfig;
  readonly maxTrailLength?: number;
}

/** Read-only 3-axis Digital Autopilot phase-plane recorder with persistence trail. */
export class AgcDapRecorder {
  private readonly maxTrailLength: number;
  private pitchTrail: DapPhasePoint[] = [];
  private rollTrail: DapPhasePoint[] = [];
  private yawTrail: DapPhasePoint[] = [];

  constructor(private readonly config: AgcDapRecorderConfig) {
    this.maxTrailLength = config.maxTrailLength ?? 60;
  }

  public reset(): void {
    this.pitchTrail = [];
    this.rollTrail = [];
    this.yawTrail = [];
  }

  public record(cpu: AgcCpu): void {
    const e = cpu.memory.erasable;
    const { cduLsbPerDeg, rateLsbPerDps, firingThreshold, axes } = this.config;

    const pushPoint = (trail: DapPhasePoint[], addrs: AgcDapAxisAddresses): void => {
      const { errAddr } = addrs;
      const error = typeof errAddr === "number" ? fromAgc15(e[errAddr]) : errAddr(e);
      const errDeg = error / cduLsbPerDeg;
      const rateDps = fromAgc15(e[addrs.rateAddr]) / rateLsbPerDps;
      const fireRaw = fromAgc15(e[addrs.fireAddr]);
      const firing: -1 | 0 | 1 =
        fireRaw > firingThreshold ? 1 : fireRaw < -firingThreshold ? -1 : 0;
      trail.push({ angleErrorDeg: errDeg, rateErrorDegPerSec: rateDps, firing });
      if (trail.length > this.maxTrailLength) {
        trail.shift();
      }
    };

    pushPoint(this.rollTrail, axes.roll);
    pushPoint(this.pitchTrail, axes.pitch);
    pushPoint(this.yawTrail, axes.yaw);
  }

  public read(cpu: AgcCpu): DapPhasePlaneState {
    const { limits, cduLsbPerDeg, rateLsbPerDps, switchLinearSec, switchQuadSec2PerDeg } =
      this.config;

    let deadbandDeg: number;
    let rateLimitDegPerSec: number;
    let wideDeadband: boolean;
    let minImpulseMode: boolean;

    if (limits.kind === "dynamic") {
      const e = cpu.memory.erasable;
      wideDeadband = fromAgc15(e[limits.wideDeadbandAddr]) !== 0;
      minImpulseMode = fromAgc15(e[limits.minImpulseAddr]) !== 0;
      deadbandDeg = fromAgc15(e[limits.deadbandAddr]) / cduLsbPerDeg;
      rateLimitDegPerSec = fromAgc15(e[limits.rateLimitAddr]) / rateLsbPerDps;
    } else {
      wideDeadband = limits.wideDeadband ?? false;
      minImpulseMode = limits.minImpulseMode ?? false;
      const deadband = limits.deadbandDeg;
      deadbandDeg =
        typeof deadband === "number"
          ? deadband
          : fromAgc15(cpu.memory.erasable[deadband.addr]) / cduLsbPerDeg;
      rateLimitDegPerSec = limits.rateLimitDegPerSec;
    }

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
        deadbandDeg,
        rateLimitDegPerSec,
        switchLinearSec,
        switchQuadSec2PerDeg,
      };
    };

    return {
      pitch: buildAxis("PITCH", this.pitchTrail),
      roll: buildAxis("ROLL", this.rollTrail),
      yaw: buildAxis("YAW", this.yawTrail),
      wideDeadband,
      minImpulseMode,
    };
  }
}

// ---------------------------------------------------------------------------
// Unified Hardware Timer Waitlist Reader
// ---------------------------------------------------------------------------

export interface AgcWaitlistTimerSpec {
  readonly counter: "time3" | "time4" | "time5" | "time6";
  readonly id: string;
  readonly routine: string;
  readonly label: string;
  readonly fallbackAddress: number;
  readonly priority: number;
  /** Optional hardware channel/bit mask gating inclusion of this timer (e.g. TIME6 enable). */
  readonly armedCheck?: { readonly channel: number; readonly mask: number };
}

/** Decode active hardware timer waitlist entries from Block II AGC counter registers and ROM symbols. */
export function readAgcWaitlist(
  cpu: AgcCpu,
  rom: AgcRomImage,
  timerSpecs: readonly AgcWaitlistTimerSpec[]
): AgcWaitlistEntry[] {
  const counters = cpu.memory.getHardwareCounters();
  const byLabel = rom.sourceMap.byLabel;
  const entries: AgcWaitlistEntry[] = [];

  for (const spec of timerSpecs) {
    if (spec.armedCheck && (cpu.getChannel(spec.armedCheck.channel) & spec.armedCheck.mask) === 0) {
      continue;
    }
    const rawCounter = counters[spec.counter] & 0o37777;
    const ticksRemaining =
      spec.counter === "time6"
        ? Math.max(1, Math.round(rawCounter / 16))
        : Math.max(0, 0o37777 - rawCounter);
    entries.push({
      id: spec.id,
      routine: spec.routine,
      address: byLabel[spec.label] ?? spec.fallbackAddress,
      ticksRemaining,
      priority: spec.priority,
      active: true,
    });
  }

  return entries;
}
