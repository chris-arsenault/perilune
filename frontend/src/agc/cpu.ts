/**
 * Complete Block II Apollo Guidance Computer (AGC) opcode-level CPU emulator.
 *
 * Implements:
 * - Full basic and extracode (EXTEND) Block II instruction set with authentic 15/16-bit
 *   ones'-complement semantics, INDEX (basic & extended), and hardware MCT timing.
 * - 10-channel priority interrupt controller (`T6RUPT`..`HANDRUPT`) with authentic fixed-memory
 *   vectors (`0o4004`..`0o4050`), inhibit rules (`INHINT`, `INRUPT`, `EXTEND`, `INDEX`, `A` overflow),
 *   `ZRUPT`/`BBRUPT`/`BRUPT` save, and `RESUME` (`INDEX 0o0017`) restoration.
 * - Exact rational-clock hardware timer advancement (`TIME1`/`TIME2`, `TIME3`/`TIME4`/`TIME5` at 10 ms,
 *   `TIME6` at 0.625 ms when enabled via Channel `0o13` bit 15) and cycle-stealing injection.
 * - Full I/O channel bus (`0o01`..`0o77`) with DSKY integration, external listeners, write history,
 *   instruction trace ring buffer, disassembler, and `AgcSnapshot` builder.
 */

import {
  AgcChannelIds,
  type AgcChannelSnapshot,
  type AgcChannelWrite,
  type AgcInterruptId,
  type AgcRegisters,
  type AgcRomImage,
  type AgcSnapshot,
  type AgcSourceLocation,
  type AgcSourceMap,
  type AgcTraceEntry,
  type AgcWaitlistEntry,
  type AgcWord,
  type DskyKey,
} from "../contracts";
import { DskyHardware, type DskyCpuBus } from "./dsky";
import { AgcAddr, AgcMemory } from "./memory";
import {
  AGC_MASK_15,
  AGC_MASK_16,
  AGC_NEG_ZERO_15,
  AGC_NEG_ZERO_16,
  AGC_POS_ONE_16,
  AGC_POS_ZERO_15,
  AGC_POS_ZERO_16,
  AGC_SIGN_15,
  AGC_SIGN_16,
  add15,
  add16,
  dasAdd,
  dvDiv,
  mpMul,
  msuSub,
  neg15,
  neg16,
  overflowCorrect16To15,
  overflowState16,
  overflowToWord16,
  signExtend15To16,
} from "./onesComplement";

/** Block II interrupt priority order (highest priority first). */
export const AGC_INTERRUPT_PRIORITY: readonly AgcInterruptId[] = [
  "T6RUPT",
  "T5RUPT",
  "T3RUPT",
  "T4RUPT",
  "KEYRUPT1",
  "KEYRUPT2",
  "UPRUPT",
  "DOWNRUPT",
  "RADARRUPT",
  "HANDRUPT",
];

/** Authentic Block II fixed-memory interrupt vector addresses in Bank 02 (`0o4004`..`0o4050`). */
export const AGC_INTERRUPT_VECTORS: Readonly<Record<AgcInterruptId, number>> = {
  T6RUPT: 0o4004,
  T5RUPT: 0o4010,
  T3RUPT: 0o4014,
  T4RUPT: 0o4020,
  KEYRUPT1: 0o4024,
  KEYRUPT2: 0o4030,
  UPRUPT: 0o4034,
  DOWNRUPT: 0o4040,
  RADARRUPT: 0o4044,
  HANDRUPT: 0o4050,
};

/** Exact rational timing constants (1 MCT = 12 master ticks @ 1.024 MHz = 3 sub-ticks @ 256 kHz). */
const SUBTICKS_PER_MCT = 3;
/** `TIME6` period: `160 / 3` MCTs = 0.625 ms (1600 Hz). */
const TIME6_PERIOD_SUBTICKS = 160;
/** `TIME1`..`TIME5` period: `2560 / 3` MCTs = 10.000 ms (100 Hz). */
const TIME10MS_PERIOD_SUBTICKS = 2560;
/** Hardware scaler LSB clock: 3200 Hz = every 80 sub-ticks. */
const SCALER_DIVISOR_SUBTICKS = 80;

const DEFAULT_TRACE_CAPACITY = 128;
const DEFAULT_CHANNEL_WRITE_CAPACITY = 64;
const TOTAL_CHANNELS = 0o100;

/** Listener notified whenever AGC software writes to an I/O channel. */
export type AgcChannelWriteListener = (event: AgcChannelWrite) => void;

/** Decoded representation of a single Block II instruction word. */
export interface DisassembledInstruction {
  mnemonic: string;
  operand: string;
  routine: string;
  comment: string;
}

/** Optional executive/scheduler metadata merged into `AgcCpu.snapshot()`. */
export interface AgcSnapshotMeta {
  waitlist?: readonly AgcWaitlistEntry[];
  execLoadPct?: number;
  coreSetsUsed?: number;
  coreSetsMax?: number;
  vacUsed?: number;
  vacMax?: number;
  restartCount?: number;
  lastAlarmCode?: number | null;
  erasableSampleCount?: number;
}

/** Configuration options for `AgcCpu`. */
export interface AgcCpuOptions {
  traceCapacity?: number;
  channelWriteCapacity?: number;
  dsky?: DskyHardware;
}

/** Format an integer as padded octal (`0o04000`, `0o010`, etc.). */
function fmtOct(value: number, width: number): string {
  return `0o${(value >>> 0).toString(8).padStart(width, "0")}`;
}

/**
 * Disassemble a 15-bit Block II AGC instruction word given `extended` (`extr`) state
 * and optional flat address / source map for symbolic enrichment.
 */
export function disassembleWord(
  word: AgcWord,
  extended: boolean,
  flatAddr?: number,
  sourceMap?: AgcSourceMap | null
): DisassembledInstruction {
  const w = word & AGC_MASK_15;
  const loc = flatAddr !== undefined && sourceMap ? sourceMap.byAddress[flatAddr] : undefined;
  const routine = loc?.routine ?? "UNKNOWN";
  const comment = loc?.comment ?? "";

  const op = (w >>> 12) & 0o7;
  const qc = (w >>> 10) & 0o3;
  const k12 = w & 0o7777;
  const k10 = w & 0o1777;
  const pc = (w >>> 9) & 0o7;
  const kc = w & 0o777;

  let mnemonic: string;
  let operand: string;

  if (!extended) {
    switch (op) {
      case 0:
        if (k12 === 0o0000) {
          mnemonic = "XXALQ";
          operand = "";
        } else if (k12 === 0o0001) {
          mnemonic = "XLQ";
          operand = "";
        } else if (k12 === 0o0002) {
          mnemonic = "RETURN";
          operand = "";
        } else if (k12 === 0o0003) {
          mnemonic = "RELINT";
          operand = "";
        } else if (k12 === 0o0004) {
          mnemonic = "INHINT";
          operand = "";
        } else if (k12 === 0o0006) {
          mnemonic = "EXTEND";
          operand = "";
        } else {
          mnemonic = "TC";
          operand = fmtOct(k12, 4);
        }
        break;
      case 1:
        if (qc === 0) {
          mnemonic = "CCS";
          operand = fmtOct(k10, 4);
        } else {
          mnemonic = "TCF";
          operand = fmtOct(k12, 4);
        }
        break;
      case 2:
        if (qc === 0) {
          mnemonic = k10 === 1 ? "DDOUBL" : "DAS";
          operand = k10 === 1 ? "" : fmtOct((k10 - 1) & 0o1777, 4);
        } else if (qc === 1) {
          mnemonic = k10 === AgcAddr.ZERO ? "ZL" : "LXCH";
          operand = k10 === AgcAddr.ZERO ? "" : fmtOct(k10, 4);
        } else if (qc === 2) {
          mnemonic = "INCR";
          operand = fmtOct(k10, 4);
        } else {
          mnemonic = "ADS";
          operand = fmtOct(k10, 4);
        }
        break;
      case 3:
        mnemonic = k12 === 0 ? "NOOP" : "CA";
        operand = k12 === 0 ? "" : fmtOct(k12, 4);
        break;
      case 4:
        mnemonic = k12 === 0 ? "COM" : "CS";
        operand = k12 === 0 ? "" : fmtOct(k12, 4);
        break;
      case 5:
        if (qc === 0) {
          if (k10 === AgcAddr.BRUPT) {
            mnemonic = "RESUME";
            operand = "";
          } else {
            mnemonic = "INDEX";
            operand = fmtOct(k10, 4);
          }
        } else if (qc === 1) {
          if (k10 === AgcAddr.BB) {
            mnemonic = "DTCB";
            operand = "";
          } else if (k10 === AgcAddr.Z) {
            mnemonic = "DTCF";
            operand = "";
          } else {
            mnemonic = "DXCH";
            operand = fmtOct((k10 - 1) & 0o1777, 4);
          }
        } else if (qc === 2) {
          if (k10 === AgcAddr.A) {
            mnemonic = "OVSK";
            operand = "";
          } else if (k10 === AgcAddr.Z) {
            mnemonic = "TCAA";
            operand = "";
          } else {
            mnemonic = "TS";
            operand = fmtOct(k10, 4);
          }
        } else {
          mnemonic = "XCH";
          operand = fmtOct(k10, 4);
        }
        break;
      case 6:
        mnemonic = k12 === 0 ? "DOUBLE" : "AD";
        operand = k12 === 0 ? "" : fmtOct(k12, 4);
        break;
      default:
        mnemonic = "MASK";
        operand = fmtOct(k12, 4);
        break;
    }
  } else {
    switch (op) {
      case 0: {
        const ioMnemonics = ["READ", "WRITE", "RAND", "WAND", "ROR", "WOR", "RXOR", "EDRUPT"];
        mnemonic = ioMnemonics[pc];
        operand = fmtOct(kc, 3);
        break;
      }
      case 1:
        if (qc === 0) {
          mnemonic = "DV";
          operand = fmtOct(k10, 4);
        } else {
          mnemonic = "BZF";
          operand = fmtOct(k12, 4);
        }
        break;
      case 2:
        if (qc === 0) {
          mnemonic = "MSU";
          operand = fmtOct(k10, 4);
        } else if (qc === 1) {
          mnemonic = k10 === AgcAddr.ZERO ? "ZQ" : "QXCH";
          operand = k10 === AgcAddr.ZERO ? "" : fmtOct(k10, 4);
        } else if (qc === 2) {
          mnemonic = "AUG";
          operand = fmtOct(k10, 4);
        } else {
          mnemonic = "DIM";
          operand = fmtOct(k10, 4);
        }
        break;
      case 3:
        mnemonic = "DCA";
        operand = fmtOct((k12 - 1) & 0o7777, 4);
        break;
      case 4:
        mnemonic = "DCS";
        operand = fmtOct((k12 - 1) & 0o7777, 4);
        break;
      case 5:
        mnemonic = "INDEX";
        operand = fmtOct(k12, 4);
        break;
      case 6:
        if (qc === 0) {
          mnemonic = "SU";
          operand = fmtOct(k10, 4);
        } else {
          mnemonic = "BZMF";
          operand = fmtOct(k12, 4);
        }
        break;
      default:
        mnemonic = k12 === 0 ? "SQUARE" : "MP";
        operand = k12 === 0 ? "" : fmtOct(k12, 4);
        break;
    }
  }

  // Prefer symbolic operand from source map when mnemonic aligns (not altered by INDEX).
  if (loc && loc.mnemonic && (loc.mnemonic === mnemonic || isPseudoAlias(loc.mnemonic, mnemonic))) {
    return {
      mnemonic: loc.mnemonic,
      operand: loc.operand,
      routine,
      comment,
    };
  }

  return { mnemonic, operand, routine, comment };
}

function isPseudoAlias(srcMnemonic: string, decodedMnemonic: string): boolean {
  if (srcMnemonic === "CAF" && decodedMnemonic === "CA") return true;
  if (srcMnemonic === "TCR" && decodedMnemonic === "TC") return true;
  if (srcMnemonic === "DAS" && decodedMnemonic === "DDOUBL") return true;
  if (srcMnemonic === "DXCH" && (decodedMnemonic === "DTCB" || decodedMnemonic === "DTCF")) {
    return true;
  }
  return false;
}

/**
 * Opcode-level Block II Apollo Guidance Computer CPU emulator.
 */
export class AgcCpu implements DskyCpuBus {
  public readonly memory = new AgcMemory();
  private idleClockCs = 0;
  public readonly dsky: DskyHardware;

  private readonly channels = new Uint16Array(TOTAL_CHANNELS);
  private readonly pendingInterrupts = new Set<AgcInterruptId>();
  private readonly channelWriteListeners = new Set<AgcChannelWriteListener>();

  private readonly traceRing: AgcTraceEntry[] = [];
  private readonly traceCapacity: number;
  private readonly channelWriteRing: AgcChannelWrite[] = [];
  private readonly channelWriteCapacity: number;

  private sourceMap: AgcSourceMap | null = null;
  private readonly disassembly = new Map<number, ReturnType<typeof disassembleWord>>();
  private entryAddress = 0o4000;

  // Architectural control flip-flops
  private extr = false;
  private inhint = false;
  private inrupt = false;
  private hasIndex = false;
  private indexVal: AgcWord = 0;

  // Pending BRUPT instruction armed by RESUME
  private hasPendingBrupt = false;
  private pendingBruptWord: AgcWord = 0;
  private pendingBruptFlatAddr = 0;

  // Exact rational hardware clock accumulators
  private cycles = 0;
  private subTickTotal = 0;
  private time6SubTicks = 0;
  private time10msSubTicks = 0;
  private pendingStolenMcts = 0;
  private totalStolenMcts = 0;
  private restartCount = 0;
  /** Writes to output channels since power-up. */
  private channelWrites = 0;

  constructor(options: AgcCpuOptions = {}) {
    this.traceCapacity = options.traceCapacity ?? DEFAULT_TRACE_CAPACITY;
    this.channelWriteCapacity = options.channelWriteCapacity ?? DEFAULT_CHANNEL_WRITE_CAPACITY;
    this.dsky = options.dsky ?? new DskyHardware();
    this.reset();
  }

  /** Load an assembled `AgcRomImage` and reset the CPU to its `entryAddress`. */
  public loadRom(rom: AgcRomImage): void {
    this.memory.loadFixedRom(rom.words);
    this.sourceMap = rom.sourceMap;
    this.disassembly.clear();
    this.entryAddress = rom.entryAddress & 0o7777;
    this.reset(this.entryAddress);
  }

  /** Reset CPU state, erasable memory, channels, timers, and DSKY (retains loaded ROM). */
  public reset(entryAddress = this.entryAddress): void {
    this.idleClockCs = 0;
    this.entryAddress = entryAddress & 0o7777;
    this.memory.reset(this.entryAddress);
    this.channels.fill(0);
    // Active-low discrete input channels (`0o30`..`0o33`) default to all-1s (unasserted).
    this.channels[AgcChannelIds.CHAN_MODE_FLAGS] = AGC_MASK_15;
    this.channels[AgcChannelIds.CHAN_HAND_CTRL] = AGC_MASK_15;
    this.channels[AgcChannelIds.CHAN_PROCEED] = AGC_MASK_15;
    this.channels[AgcChannelIds.CHAN_RADAR_DATA] = AGC_MASK_15;

    this.pendingInterrupts.clear();
    this.traceRing.length = 0;
    this.channelWriteRing.length = 0;

    this.extr = false;
    this.inhint = false;
    this.inrupt = false;
    this.hasIndex = false;
    this.indexVal = 0;
    this.hasPendingBrupt = false;
    this.pendingBruptWord = 0;
    this.pendingBruptFlatAddr = 0;

    this.cycles = 0;
    this.subTickTotal = 0;
    this.time6SubTicks = 0;
    this.time10msSubTicks = 0;
    this.pendingStolenMcts = 0;
    this.totalStolenMcts = 0;
    this.restartCount = 0;
    this.dsky.reset();
  }

  /**
   * Perform a hardware GOJAM / BAILOUT software restart: jumps to `entryAddress`,
   * clears interrupt/EXTEND/INDEX latches, preserves erasable core (just like Apollo 11 1202!),
   * and illuminates the DSKY RESTART lamp.
   */
  public triggerRestart(alarmCode?: number): void {
    this.restartCount += 1;
    this.memory.z = this.entryAddress & 0o7777;
    this.extr = false;
    this.inhint = false;
    this.inrupt = false;
    this.hasIndex = false;
    this.indexVal = 0;
    this.hasPendingBrupt = false;
    this.pendingInterrupts.clear();
    this.memory.syncRegisterMirrors();
    this.dsky.setRestartLamp(true);
    if (alarmCode !== undefined) {
      this.dsky.latchAlarm(alarmCode);
    }
  }

  /** Register a listener invoked on every AGC channel write; returns an unsubscribe function. */
  public onChannelWrite(listener: AgcChannelWriteListener): () => void {
    this.channelWriteListeners.add(listener);
    return () => {
      this.channelWriteListeners.delete(listener);
    };
  }

  /** Request a Block II hardware interrupt (latched until serviced by priority). */
  public requestInterrupt(interrupt: AgcInterruptId): void {
    this.pendingInterrupts.add(interrupt);
  }

  /** Clear a pending hardware interrupt latch. */
  public clearInterrupt(interrupt: AgcInterruptId): void {
    this.pendingInterrupts.delete(interrupt);
  }

  /** Inspect currently latched (pending) interrupts. */
  public getPendingInterrupts(): readonly AgcInterruptId[] {
    return AGC_INTERRUPT_PRIORITY.filter((id) => this.pendingInterrupts.has(id));
  }

  /** Convenience helper to press a DSKY key through `this.dsky` onto this CPU's I/O bus. */
  public pressDskyKey(key: DskyKey): void {
    this.dsky.pressKey(key, this);
  }

  /** Release the DSKY `PRO` key discrete on Channel `0o32` bit 14. */
  public releaseDskyProceed(): void {
    this.dsky.releaseProceed(this);
  }

  /**
   * Inject cycle-stealing counter increments (e.g. Rendezvous Radar SLEW mode during Apollo 11
   * 1202 Executive Overflow). Deducted from CPU instruction budget during `advanceMcts()`.
   */
  public injectCycleSteal(mcts: number): void {
    if (mcts > 0) {
      this.pendingStolenMcts += Math.trunc(mcts);
    }
  }

  /** Total MCTs run since reset. */
  public getCycles(): number {
    return this.cycles;
  }

  /** Total MCTs consumed by injected cycle steals since reset. */
  public getTotalStolenMcts(): number {
    return this.totalStolenMcts;
  }

  /** Read the current 15-bit value of an I/O channel (`0o01`..`0o77`). */
  public getChannel(channel: number): AgcWord {
    const ch = channel & 0o77;
    if (ch === AgcChannelIds.CHAN_L) {
      return this.memory.l & AGC_MASK_15;
    }
    if (ch === AgcChannelIds.CHAN_Q) {
      return overflowCorrect16To15(this.memory.q);
    }
    if (ch === AgcChannelIds.CHAN_SUPERBNK) {
      return this.memory.superbank & 0o160;
    }
    return this.channels[ch] & AGC_MASK_15;
  }

  /**
   * Hardware input: set a counter cell (`0o24`..`0o60`) that external electronics drive,
   * such as a CDU angle, hand controller or radar word.
   */
  public setInputCounter(counterAddr: number, value: AgcWord): void {
    this.assertCounterCell(counterAddr);
    this.memory.erasable[counterAddr] = value & AGC_MASK_15;
  }

  /** Hardware input: apply signed `PINC`/`MINC` pulses to a counter cell. */
  public pulseInputCounter(counterAddr: number, pulses: number): void {
    this.assertCounterCell(counterAddr);
    for (let i = 0; i < pulses; i++) this.memory.pinc(counterAddr);
    for (let i = 0; i > pulses; i--) this.memory.minc(counterAddr);
  }

  private assertCounterCell(addr: number): void {
    if (addr < AgcAddr.TIME2 || addr > AgcAddr.ALTM) {
      throw new RangeError(`0o${addr.toString(8)} is not a hardware counter cell`);
    }
  }

  /** Set an external input channel value (e.g. DSKY keypad, hand controller, radar discretes). */
  public setExternalChannel(channel: number, value: AgcWord): void {
    const ch = channel & 0o77;
    const masked = value & AGC_MASK_15;
    if (ch === AgcChannelIds.CHAN_SUPERBNK) {
      this.channels[ch] = masked & 0o160;
      this.memory.setSuperbank(masked);
      return;
    }
    this.channels[ch] = masked;
  }

  /** Return a full architectural `AgcRegisters` snapshot. */
  public getRegisters(): AgcRegisters {
    this.memory.syncRegisterMirrors();
    return {
      a: this.memory.a & AGC_MASK_16,
      l: this.memory.l & AGC_MASK_15,
      q: this.memory.q & AGC_MASK_16,
      z: this.memory.z & 0o7777,
      eb: this.memory.eb,
      fb: this.memory.fb,
      bb: this.memory.bb,
      superbank: this.memory.superbank,
      arupt: this.memory.erasable[AgcAddr.ARUPT],
      lrupt: this.memory.erasable[AgcAddr.LRUPT],
      qrupt: this.memory.erasable[AgcAddr.QRUPT],
      zrupt: this.memory.erasable[AgcAddr.ZRUPT],
      bbrupt: this.memory.erasable[AgcAddr.BBRUPT],
      brupt: this.memory.erasable[AgcAddr.BRUPT],
      extr: this.extr,
      inhint: this.inhint,
      inrupt: this.inrupt,
      indexVal: this.indexVal,
      cycles: this.cycles,
    };
  }

  /** Return the loaded source map (if any). */
  public getSourceMap(): AgcSourceMap | null {
    return this.sourceMap;
  }

  /**
   * Execute a single Block II AGC instruction (handling pending interrupts at valid boundaries,
   * `INDEX`, `EXTEND`, and advancing hardware timers by the instruction's MCT cost).
   */
  public stepInstruction(): AgcTraceEntry {
    return this.executeInstruction(true)!;
  }

  private executeInstruction(recordTrace: boolean): AgcTraceEntry | null {
    // Service highest-priority pending interrupt if no inhibit condition is active.
    this.tryServiceInterrupt();

    const fetchCycle = this.cycles;
    const extended = this.extr;
    let rawWord: AgcWord;
    let flatAddr: number;

    if (this.hasPendingBrupt) {
      // Execute the saved instruction word restored by RESUME; Z already points to ZRUPT.
      rawWord = this.pendingBruptWord & AGC_MASK_15;
      flatAddr = this.pendingBruptFlatAddr;
      this.hasPendingBrupt = false;
    } else {
      const pc = this.memory.z & 0o7777;
      flatAddr = recordTrace ? this.memory.resolveCpuAddress(pc).flat : 0;
      rawWord = this.memory.read15(pc);
      this.memory.z = (pc + 1) & 0o7777;
    }

    // Apply pending ones'-complement INDEX offset to the fetched instruction word.
    let effWord = rawWord;
    const wasIndexed = this.hasIndex;
    if (this.hasIndex) {
      effWord = add15(rawWord, this.indexVal);
      this.hasIndex = false;
      this.indexVal = 0;
    }

    // Clear EXTEND before dispatch (EXTEND or extended INDEX may re-arm it).
    this.extr = false;

    const mctCost = this.executeWord(effWord, extended);
    this.memory.syncRegisterMirrors();

    // Advance cycles and hardware timers.
    this.advanceHardwareClock(mctCost);

    if (!recordTrace) {
      return null;
    }

    const dis = this.disassembleCached(effWord, extended, wasIndexed ? -1 : flatAddr);

    const entry: AgcTraceEntry = {
      cycle: fetchCycle,
      address: flatAddr >= 0 ? flatAddr : 0,
      word: effWord,
      extended,
      mnemonic: dis.mnemonic,
      operand: dis.operand,
      routine: dis.routine,
      aAfter: this.memory.a & AGC_MASK_16,
      lAfter: this.memory.l & AGC_MASK_15,
      zAfter: this.memory.z & 0o7777,
      mctCost,
    };

    if (this.traceCapacity > 0) {
      if (this.traceRing.length >= this.traceCapacity) {
        this.traceRing.shift();
      }
      this.traceRing.push(entry);
    }

    return entry;
  }

  /** Disassembly is a pure function of the word and address, and loops repeat both constantly. */
  private disassembleCached(
    word: AgcWord,
    extended: boolean,
    flatAddr: number
  ): ReturnType<typeof disassembleWord> {
    const key = ((flatAddr + 1) * 2 + (extended ? 1 : 0)) * 0o200000 + (word & 0o177777);
    let dis = this.disassembly.get(key);
    if (!dis) {
      dis = disassembleWord(word, extended, flatAddr < 0 ? undefined : flatAddr, this.sourceMap);
      this.disassembly.set(key, dis);
    }
    return dis;
  }

  /**
   * Let the 100 Hz mission clock (`TIME2`/`TIME1`) count on while no instructions run, for coast
   * periods too long to emulate. Fractions of a count carry over to the next call.
   */
  public runClockOnly(seconds: number): void {
    this.idleClockCs += Math.max(0, seconds) * 100;
    const counts = Math.floor(this.idleClockCs);
    if (counts === 0) return;
    this.idleClockCs -= counts;
    const e = this.memory.erasable;
    const total = e[AgcAddr.TIME2] * 16_384 + e[AgcAddr.TIME1] + counts;
    e[AgcAddr.TIME1] = total % 16_384;
    e[AgcAddr.TIME2] = Math.floor(total / 16_384) % 16_384;
  }

  /**
   * Advance the AGC by at least `mctBudget` Memory Cycle Times, accounting for any injected
   * cycle-stealing counter stalls before executing CPU instructions. Stops early once
   * `until` holds, which is asked after each instruction that writes an output channel.
   */
  public advanceMcts(
    mctBudget: number,
    until?: () => boolean
  ): {
    executedInstructions: number;
    mctsAdvanced: number;
    stolenMcts: number;
  } {
    if (mctBudget <= 0) {
      return { executedInstructions: 0, mctsAdvanced: 0, stolenMcts: 0 };
    }

    let spent = 0;
    let executedInstructions = 0;
    let stolenThisSlice = 0;

    // First honor any pending cycle-stealing counter bursts (advances timers without CPU execution).
    if (this.pendingStolenMcts > 0) {
      const consume = Math.min(this.pendingStolenMcts, Math.trunc(mctBudget));
      if (consume > 0) {
        this.pendingStolenMcts -= consume;
        this.totalStolenMcts += consume;
        this.advanceHardwareClock(consume);
        spent += consume;
        stolenThisSlice += consume;
      }
    }

    const traceTailStart = until ? 0 : mctBudget - this.traceCapacity * 8;
    let writesBefore = this.channelWrites;
    while (spent < mctBudget) {
      const cyclesBefore = this.cycles;
      this.executeInstruction(this.traceCapacity > 0 && spent >= traceTailStart);
      spent += this.cycles - cyclesBefore;
      executedInstructions += 1;
      if (until && this.channelWrites !== writesBefore) {
        if (until()) break;
        writesBefore = this.channelWrites;
      }
    }

    return { executedInstructions, mctsAdvanced: spent, stolenMcts: stolenThisSlice };
  }

  /** Build a complete `AgcSnapshot` matching `src/contracts/agc.ts`. */
  public snapshot(meta: AgcSnapshotMeta = {}): AgcSnapshot {
    const registers = this.getRegisters();
    const dskyState = this.dsky.getState();

    const resolvedZ = this.memory.resolveCpuAddress(registers.z);
    const currentLocation: AgcSourceLocation | null =
      resolvedZ.space === "fixed" && this.sourceMap
        ? (this.sourceMap.byAddress[resolvedZ.flat] ?? null)
        : null;

    const trackedChannels: Record<number, AgcWord> = {};
    for (const ch of Object.values(AgcChannelIds)) {
      trackedChannels[ch] = this.getChannel(ch);
    }
    for (let ch = 1; ch < TOTAL_CHANNELS; ch++) {
      if (this.channels[ch] !== 0 && trackedChannels[ch] === undefined) {
        trackedChannels[ch] = this.channels[ch];
      }
    }

    const channelSnapshot: AgcChannelSnapshot = {
      values: trackedChannels,
      recentWrites: [...this.channelWriteRing],
    };

    return {
      registers,
      counters: this.memory.getHardwareCounters(),
      dsky: dskyState,
      channels: channelSnapshot,
      trace: [...this.traceRing],
      waitlist: meta.waitlist ? [...meta.waitlist] : [],
      currentRoutine: currentLocation?.routine ?? "IDLE",
      currentLocation,
      execLoadPct: meta.execLoadPct ?? 0,
      coreSetsUsed: meta.coreSetsUsed ?? 0,
      coreSetsMax: meta.coreSetsMax ?? 8,
      vacUsed: meta.vacUsed ?? 0,
      vacMax: meta.vacMax ?? 5,
      restartCount: meta.restartCount ?? this.restartCount,
      lastAlarmCode: meta.lastAlarmCode !== undefined ? meta.lastAlarmCode : dskyState.alarmCode,
      erasableSample: this.memory.sampleErasable(meta.erasableSampleCount ?? 256),
    };
  }

  /** Check Block II interrupt inhibit conditions and enter the highest-priority pending ISR. */
  private tryServiceInterrupt(): boolean {
    if (
      this.pendingInterrupts.size === 0 ||
      this.inrupt ||
      this.inhint ||
      this.extr ||
      this.hasIndex ||
      this.hasPendingBrupt ||
      overflowState16(this.memory.a) !== 0
    ) {
      return false;
    }

    let selected: AgcInterruptId | null = null;
    for (const candidate of AGC_INTERRUPT_PRIORITY) {
      if (this.pendingInterrupts.has(candidate)) {
        selected = candidate;
        break;
      }
    }
    if (!selected) return false;

    this.pendingInterrupts.delete(selected);

    const pc = this.memory.z & 0o7777;
    const savedInstruction = this.memory.read15(pc);

    // Hardware saves ZRUPT = Z + 1, BBRUPT = BB, BRUPT = mem[Z].
    this.memory.erasable[AgcAddr.ZRUPT] = (pc + 1) & 0o7777;
    this.memory.erasable[AgcAddr.BBRUPT] = this.memory.bb;
    this.memory.erasable[AgcAddr.BRUPT] = savedInstruction;

    this.inrupt = true;
    this.memory.z = AGC_INTERRUPT_VECTORS[selected];
    this.memory.syncRegisterMirrors();
    // Authentic Block II hardware RUPT sequence consumes 2 MCTs on interrupt entry.
    this.advanceHardwareClock(2);
    return true;
  }

  /** Advance exact rational hardware timers (`TIME1`..`TIME6`) and scaler channels. */
  private advanceHardwareClock(mcts: number): void {
    this.cycles += mcts;
    const deltaSub = mcts * SUBTICKS_PER_MCT;
    this.subTickTotal += deltaSub;

    // Update 28-bit hardware time scaler channels `0o04` (low) and `0o03` (high).
    const scalerTicks = Math.floor(this.subTickTotal / SCALER_DIVISOR_SUBTICKS);
    this.channels[AgcChannelIds.CHAN_LOSCALAR] = scalerTicks & 0o37777;
    this.channels[AgcChannelIds.CHAN_HISCALAR] = (scalerTicks >>> 14) & 0o37777;

    // TIME6: 0.625 ms (160 sub-ticks) when enabled via Channel `0o13` bit 15 (`0o40000`).
    this.time6SubTicks += deltaSub;
    while (this.time6SubTicks >= TIME6_PERIOD_SUBTICKS) {
      this.time6SubTicks -= TIME6_PERIOD_SUBTICKS;
      if ((this.channels[AgcChannelIds.CHAN_RADAR_CTRL] & 0o40000) !== 0) {
        const res = this.memory.dinc(AgcAddr.TIME6);
        if (res.zeroCrossing) {
          this.channels[AgcChannelIds.CHAN_RADAR_CTRL] &= ~0o40000;
          this.requestInterrupt("T6RUPT");
        }
      }
    }

    // TIME1..TIME5: 10.000 ms (2560 sub-ticks).
    this.time10msSubTicks += deltaSub;
    while (this.time10msSubTicks >= TIME10MS_PERIOD_SUBTICKS) {
      this.time10msSubTicks -= TIME10MS_PERIOD_SUBTICKS;

      const t1 = this.memory.pinc(AgcAddr.TIME1);
      if (t1.positiveOverflow) {
        this.memory.pinc(AgcAddr.TIME2);
      }
      const t3 = this.memory.pinc(AgcAddr.TIME3);
      if (t3.positiveOverflow) {
        this.requestInterrupt("T3RUPT");
      }
      const t4 = this.memory.pinc(AgcAddr.TIME4);
      if (t4.positiveOverflow) {
        this.requestInterrupt("T4RUPT");
      }
      const t5 = this.memory.pinc(AgcAddr.TIME5);
      if (t5.positiveOverflow) {
        this.requestInterrupt("T5RUPT");
      }
    }
  }

  /** Execute a single decoded Block II instruction word and return its MCT cost. */
  private executeWord(word: AgcWord, extended: boolean): number {
    const op = (word >>> 12) & 0o7;
    const qc = (word >>> 10) & 0o3;
    const k12 = word & 0o7777;
    const k10 = word & 0o1777;

    if (!extended) {
      return this.executeBasic(op, qc, k12, k10);
    }
    return this.executeExtracode(op, qc, k12, k10, word);
  }

  private executeBasic(op: number, qc: number, k12: number, k10: number): number {
    switch (op) {
      case 0: // TC K (and special TC 0..6)
        return this.execTc(k12);

      case 1:
        if (qc === 0) {
          // CCS K (Count, Compare, and Skip)
          return this.execCcs(k10);
        }
        // TCF K (Transfer Control to Fixed)
        this.memory.z = k12;
        return 1;

      case 2:
        if (qc === 0) {
          // DAS K (Double Add to Storage)
          return this.execDas(k10);
        }
        if (qc === 1) {
          // LXCH K (Exchange L and K)
          return this.execLxch(k10);
        }
        if (qc === 2) {
          // INCR K (Increment K by +1)
          return this.execIncr(k10);
        }
        // ADS K (Add A to Storage)
        return this.execAds(k10);

      case 3: // CA K (Clear and Add)
        this.memory.a = this.memory.read16(k12);
        return 2;

      case 4: // CS K (Clear and Subtract)
        this.memory.a = neg16(this.memory.read16(k12));
        return 2;

      case 5:
        if (qc === 0) {
          // INDEX K (with special RESUME = INDEX 0o0017)
          if (k10 === AgcAddr.BRUPT) {
            return this.execResume();
          }
          this.indexVal = this.memory.read15(k10);
          this.hasIndex = true;
          return 2;
        }
        if (qc === 1) {
          // DXCH K (Double Exchange)
          return this.execDxch(k10);
        }
        if (qc === 2) {
          // TS K (Transfer to Storage with overflow check & skip)
          return this.execTs(k10);
        }
        // XCH K (Exchange A and K)
        return this.execXch(k10);

      case 6: // AD K (Add to A)
        this.memory.a = add16(this.memory.a, this.memory.read16(k12));
        return 2;

      default: {
        // MASK K (Bitwise AND)
        const a15 = overflowCorrect16To15(this.memory.a);
        const m15 = this.memory.read15(k12);
        this.memory.a = signExtend15To16(a15 & m15);
        return 2;
      }
    }
  }

  private executeExtracode(
    op: number,
    qc: number,
    k12: number,
    k10: number,
    word: AgcWord
  ): number {
    switch (op) {
      case 0: {
        const pc = (word >>> 9) & 0o7;
        const kc = word & 0o777;
        return this.execIoChannel(pc, kc);
      }

      case 1:
        if (qc === 0) {
          // DV K (Divide)
          const divisor = this.memory.read15(k10);
          const { a16, l15 } = dvDiv(this.memory.a, this.memory.l, divisor);
          this.memory.a = a16;
          this.memory.l = l15;
          return 6;
        }
        // BZF K (Branch on Zero to Fixed: +0 or -0)
        if (this.memory.a === AGC_POS_ZERO_16 || this.memory.a === AGC_NEG_ZERO_16) {
          this.memory.z = k12;
          return 1;
        }
        return 2;

      case 2:
        if (qc === 0) {
          // MSU K (Modular Subtract)
          this.memory.a = msuSub(this.memory.a, this.memory.read15(k10));
          return 2;
        }
        if (qc === 1) {
          // QXCH K (Exchange Q and K)
          return this.execQxch(k10);
        }
        if (qc === 2) {
          // AUG K (Augment away from zero)
          return this.execAug(k10);
        }
        // DIM K (Diminish toward zero)
        return this.execDim(k10);

      case 3: {
        // DCA K (Double Clear and Add: A = mem[K-1], L = mem[K])
        const hiAddr = (k12 - 1) & 0o7777;
        const hi = this.memory.read16(hiAddr);
        const lo = this.memory.read15(k12);
        this.memory.a = hi;
        this.memory.l = lo;
        return 3;
      }

      case 4: {
        // DCS K (Double Clear and Subtract: A = ~mem[K-1], L = ~mem[K])
        const hiAddr = (k12 - 1) & 0o7777;
        const hi = this.memory.read16(hiAddr);
        const lo = this.memory.read15(k12);
        this.memory.a = neg16(hi);
        this.memory.l = neg15(lo);
        return 3;
      }

      case 5:
        // Extended INDEX K (12-bit address; preserves extr = true for next instruction!)
        this.indexVal = this.memory.read15(k12);
        this.hasIndex = true;
        this.extr = true;
        return 2;

      case 6:
        if (qc === 0) {
          // SU K (Subtract erasable K from A)
          this.memory.a = add16(this.memory.a, neg16(this.memory.read16(k10)));
          return 2;
        }
        // BZMF K (Branch on Zero or Minus to Fixed)
        if (this.memory.a === AGC_POS_ZERO_16 || (this.memory.a & AGC_SIGN_16) !== 0) {
          this.memory.z = k12;
          return 1;
        }
        return 2;

      default: {
        // MP K (Multiply: (A, L) = A * mem[K])
        const m15 = this.memory.read15(k12);
        const { a16, l15 } = mpMul(this.memory.a, m15);
        this.memory.a = a16;
        this.memory.l = l15;
        return 3;
      }
    }
  }

  private execTc(k12: number): number {
    switch (k12) {
      case 0o0000: // XXALQ: execute A, L, then return via Q (1 MCT)
        this.memory.q = this.memory.z & 0o7777;
        this.memory.z = AgcAddr.A;
        return 1;
      case 0o0001: // XLQ: execute L, then return via Q (1 MCT)
        this.memory.q = this.memory.z & 0o7777;
        this.memory.z = AgcAddr.L;
        return 1;
      case 0o0002: // RETURN: jump to return address in Q
        this.memory.z = this.memory.q & 0o7777;
        return 2;
      case 0o0003: // RELINT: release interrupt inhibit
        this.inhint = false;
        return 1;
      case 0o0004: // INHINT: inhibit interrupts
        this.inhint = true;
        return 1;
      case 0o0006: // EXTEND: mark next instruction as extracode
        this.extr = true;
        return 1;
      default:
        // Standard TC K: save return address in Q and jump to K
        this.memory.q = this.memory.z & 0o7777;
        this.memory.z = k12;
        return 1;
    }
  }

  private execCcs(k10: number): number {
    const v16 = this.memory.read16(k10);
    if (v16 === AGC_POS_ZERO_16) {
      // Equal to +0 -> skip 1
      this.memory.a = AGC_POS_ZERO_16;
      this.memory.z = (this.memory.z + 1) & 0o7777;
    } else if (v16 === AGC_NEG_ZERO_16) {
      // Equal to -0 -> skip 3
      this.memory.a = AGC_POS_ZERO_16;
      this.memory.z = (this.memory.z + 3) & 0o7777;
    } else if ((v16 & AGC_SIGN_16) === 0) {
      // Greater than +0 -> no skip, A = DABS(v) = v - 1
      this.memory.a = (v16 - 1) & AGC_MASK_16;
    } else {
      // Less than -0 -> skip 2, A = DABS(v) = (~v) - 1
      const mag = (~v16 & AGC_MASK_16) - 1;
      this.memory.a = mag & AGC_MASK_16;
      this.memory.z = (this.memory.z + 2) & 0o7777;
    }
    return 2;
  }

  private execDas(k10: number): number {
    const hiAddr = (k10 - 1) & 0o1777;
    const flatHi = this.memory.resolveErasableAddress(hiAddr);
    const flatLo = this.memory.resolveErasableAddress(k10);

    const aOrig = this.memory.a;
    const lOrig = this.memory.l;
    const memHi = this.memory.read16(hiAddr);
    const memLo = this.memory.read15(k10);

    const res = dasAdd(aOrig, lOrig, memHi, memLo);

    // Special case: DDOUBL (`DAS A`, machine operand K = 1 => hi = A, lo = L).
    if (flatHi === AgcAddr.A && flatLo === AgcAddr.L) {
      this.memory.a = res.hi16;
      this.memory.l = res.lo15;
      return 3;
    }

    this.memory.write15(k10, res.lo15);
    this.memory.write15(hiAddr, res.hi15);

    if (flatLo !== AgcAddr.L && flatHi !== AgcAddr.L) {
      this.memory.l = AGC_POS_ZERO_15;
    }
    if (flatHi !== AgcAddr.A && flatLo !== AgcAddr.A) {
      this.memory.a = overflowToWord16(res.hiOverflow);
    }
    return 3;
  }

  private execLxch(k10: number): number {
    const flat = this.memory.resolveErasableAddress(k10);
    if (flat === AgcAddr.L) return 2;
    const oldL = this.memory.l & AGC_MASK_15;
    const oldM = this.memory.read15(k10);
    this.memory.l = oldM;
    this.memory.write15(k10, oldL);
    return 2;
  }

  private execQxch(k10: number): number {
    const flat = this.memory.resolveErasableAddress(k10);
    if (flat === AgcAddr.Q) return 2;
    const oldQ = this.memory.q & AGC_MASK_16;
    const oldM = this.memory.read16(k10);
    this.memory.q = oldM;
    this.memory.write16(k10, oldQ);
    return 2;
  }

  private execIncr(k10: number): number {
    const flat = this.memory.resolveErasableAddress(k10);
    if (flat === AgcAddr.A || flat === AgcAddr.Q) {
      const sum16 = add16(this.memory.read16(k10), AGC_POS_ONE_16);
      this.memory.write16(k10, sum16);
    } else {
      const sum16 = add16(signExtend15To16(this.memory.read15(k10)), AGC_POS_ONE_16);
      this.memory.write15(k10, overflowCorrect16To15(sum16));
    }
    return 2;
  }

  private execAds(k10: number): number {
    const sum16 = add16(this.memory.a, this.memory.read16(k10));
    this.memory.a = sum16;
    const flat = this.memory.resolveErasableAddress(k10);
    if (flat !== AgcAddr.A) {
      this.memory.write16(k10, sum16);
    }
    return 2;
  }

  private execDxch(k10: number): number {
    const hiAddr = (k10 - 1) & 0o1777;
    const flatHi = this.memory.resolveErasableAddress(hiAddr);
    const flatLo = this.memory.resolveErasableAddress(k10);

    // Special Block II overlapping register rotation: `DXCH L` (`0o52002`, hi=L, lo=Q).
    // Rotates (A, L, Q): full 16-bit Q -> A, overflow-corrected A -> L, sign-extended L -> Q.
    if (flatHi === AgcAddr.L && flatLo === AgcAddr.Q) {
      const oldA = this.memory.a & AGC_MASK_16;
      const oldL = this.memory.l & AGC_MASK_15;
      const oldQ = this.memory.q & AGC_MASK_16;
      this.memory.a = oldQ;
      this.memory.l = overflowCorrect16To15(oldA);
      this.memory.q = signExtend15To16(oldL);
      return 3;
    }

    const oldA = this.memory.a;
    const oldL = this.memory.l & AGC_MASK_15;
    const oldHi = this.memory.read16(hiAddr);
    const oldLo = this.memory.read15(k10);

    this.memory.a = oldHi;
    this.memory.l = oldLo;
    // Write low word (e.g. BB for DTCB) before high word (e.g. Z for DTCB).
    this.memory.write15(k10, oldL);
    this.memory.write16(hiAddr, oldA);
    return 3;
  }

  private execTs(k10: number): number {
    const ov = overflowState16(this.memory.a);
    const val15 = overflowCorrect16To15(this.memory.a);
    const flat = this.memory.resolveErasableAddress(k10);

    if (flat !== AgcAddr.A) {
      this.memory.write15(k10, val15);
    }

    if (ov !== 0) {
      this.memory.a = overflowToWord16(ov);
      this.memory.z = (this.memory.z + 1) & 0o7777;
    }
    return 2;
  }

  private execXch(k10: number): number {
    const flat = this.memory.resolveErasableAddress(k10);
    if (flat === AgcAddr.A) return 2;
    const oldA = this.memory.a;
    const oldM = this.memory.read16(k10);
    this.memory.a = oldM;
    this.memory.write16(k10, oldA);
    return 2;
  }

  private execAug(k10: number): number {
    const flat = this.memory.resolveErasableAddress(k10);
    if (flat === AgcAddr.A || flat === AgcAddr.Q) {
      const cur = this.memory.read16(k10);
      const delta = (cur & AGC_SIGN_16) === 0 ? AGC_POS_ONE_16 : 0o177776;
      this.memory.write16(k10, add16(cur, delta));
    } else {
      const cur = this.memory.read15(k10);
      const delta = (cur & AGC_SIGN_15) === 0 ? AGC_POS_ONE_16 : 0o177776;
      const res16 = add16(signExtend15To16(cur), delta);
      this.memory.write15(k10, overflowCorrect16To15(res16));
    }
    return 2;
  }

  private execDim(k10: number): number {
    const flat = this.memory.resolveErasableAddress(k10);
    if (flat === AgcAddr.A || flat === AgcAddr.Q) {
      const cur = this.memory.read16(k10);
      if (cur !== AGC_POS_ZERO_16 && cur !== AGC_NEG_ZERO_16) {
        const next = (cur & AGC_SIGN_16) === 0 ? cur - 1 : cur + 1;
        this.memory.write16(k10, next & AGC_MASK_16);
      }
    } else {
      const cur = this.memory.read15(k10);
      if (cur !== AGC_POS_ZERO_15 && cur !== AGC_NEG_ZERO_15) {
        const next = (cur & AGC_SIGN_15) === 0 ? cur - 1 : cur + 1;
        this.memory.write15(k10, next & AGC_MASK_15);
      }
    }
    return 2;
  }

  private execResume(): number {
    const savedZ = this.memory.erasable[AgcAddr.ZRUPT] & 0o7777;
    const savedBB = this.memory.erasable[AgcAddr.BBRUPT] & AGC_MASK_15;
    const savedBrupt = this.memory.erasable[AgcAddr.BRUPT] & AGC_MASK_15;

    this.inrupt = false;
    this.memory.setBB(savedBB);
    this.memory.z = savedZ;

    // Resolve the original address (ZRUPT - 1) under restored banks for accurate trace metadata.
    const origPc = (savedZ - 1) & 0o7777;
    const resolved = this.memory.resolveCpuAddress(origPc);
    this.pendingBruptWord = savedBrupt;
    this.pendingBruptFlatAddr = resolved.flat;
    this.hasPendingBrupt = true;
    return 2;
  }

  private execIoChannel(pc: number, kc: number): number {
    const ch = kc & 0o77;

    // Channel 0o02 (`CHAN_Q`) mirrors the full 16-bit Q register for all channel operations.
    if (ch === AgcChannelIds.CHAN_Q) {
      switch (pc) {
        case 0: // READ Q
          this.memory.a = this.memory.q & AGC_MASK_16;
          return 2;
        case 1: // WRITE Q
          this.memory.q = this.memory.a & AGC_MASK_16;
          return 2;
        case 2: // RAND Q
          this.memory.a = this.memory.a & this.memory.q & AGC_MASK_16;
          return 2;
        case 3: {
          // WAND Q
          const res = this.memory.a & this.memory.q & AGC_MASK_16;
          this.memory.q = res;
          this.memory.a = res;
          return 2;
        }
        case 4: // ROR Q
          this.memory.a = (this.memory.a | this.memory.q) & AGC_MASK_16;
          return 2;
        case 5: {
          // WOR Q
          const res = (this.memory.a | this.memory.q) & AGC_MASK_16;
          this.memory.q = res;
          this.memory.a = res;
          return 2;
        }
        case 6: // RXOR Q
          this.memory.a = (this.memory.a ^ this.memory.q) & AGC_MASK_16;
          return 2;
        default:
          return 3;
      }
    }

    switch (pc) {
      case 0: // READ KC
        this.memory.a = signExtend15To16(this.getChannel(ch));
        return 2;

      case 1: // WRITE KC
        this.writeChannelFromCpu(ch, overflowCorrect16To15(this.memory.a));
        return 2;

      case 2: {
        // RAND KC
        const a15 = overflowCorrect16To15(this.memory.a);
        const res = a15 & this.getChannel(ch);
        this.memory.a = signExtend15To16(res);
        return 2;
      }

      case 3: {
        // WAND KC
        const a15 = overflowCorrect16To15(this.memory.a);
        const res = a15 & this.getChannel(ch);
        this.writeChannelFromCpu(ch, res);
        this.memory.a = signExtend15To16(res);
        return 2;
      }

      case 4: {
        // ROR KC
        const a15 = overflowCorrect16To15(this.memory.a);
        const res = a15 | this.getChannel(ch);
        this.memory.a = signExtend15To16(res);
        return 2;
      }

      case 5: {
        // WOR KC
        const a15 = overflowCorrect16To15(this.memory.a);
        const res = a15 | this.getChannel(ch);
        this.writeChannelFromCpu(ch, res);
        this.memory.a = signExtend15To16(res);
        return 2;
      }

      case 6: {
        // RXOR KC
        const a15 = overflowCorrect16To15(this.memory.a);
        const res = a15 ^ this.getChannel(ch);
        this.memory.a = signExtend15To16(res);
        return 2;
      }

      default: // EDRUPT (ground-support test instruction, safe no-op in flight)
        return 3;
    }
  }

  private writeChannelFromCpu(ch: number, value: AgcWord): void {
    const masked = value & AGC_MASK_15;
    if (ch === AgcChannelIds.CHAN_L) {
      this.memory.l = masked;
      return;
    }
    if (ch === AgcChannelIds.CHAN_Q) {
      this.memory.q = signExtend15To16(masked);
      return;
    }
    if (ch === AgcChannelIds.CHAN_HISCALAR || ch === AgcChannelIds.CHAN_LOSCALAR) {
      return; // Hardware time scalers are read-only from software.
    }

    const prevValue = this.channels[ch] & AGC_MASK_15;
    const stored = ch === AgcChannelIds.CHAN_SUPERBNK ? masked & 0o160 : masked;
    this.channels[ch] = stored;
    this.channelWrites++;

    if (ch === AgcChannelIds.CHAN_SUPERBNK) {
      this.memory.setSuperbank(stored);
    }

    const event: AgcChannelWrite = {
      cycle: this.cycles,
      channel: ch,
      value: stored,
      prevValue,
    };

    if (this.channelWriteCapacity > 0) {
      if (this.channelWriteRing.length >= this.channelWriteCapacity) {
        this.channelWriteRing.shift();
      }
      this.channelWriteRing.push(event);
    }

    this.dsky.handleChannelWrite(ch, stored);
    for (const listener of this.channelWriteListeners) {
      listener(event);
    }
  }
}
