/**
 * Block II Apollo Guidance Computer (AGC) domain contracts.
 *
 * Word representation:
 * - Standard memory words are 15-bit ones'-complement integers stored in JS numbers
 *   in the range `0o00000`..`0o77777` (0..32767).
 * - Bit 15 (`0o40000`) is the sign bit (`+0 = 0o00000`, `-0 = 0o77777`).
 * - Internal 16-bit registers (`A`, `Q`) carry an extra sign/overflow bit (bit 16, `0o100000`).
 */

/** 15-bit ones'-complement Block II AGC word (`0o00000`..`0o77777`). */
export type AgcWord = number;

/** Total erasable (RAM) core memory words in the Block II AGC (8 banks x 256 words). */
export const AGC_ERASABLE_WORDS = 2048;

/** Total fixed (ROM rope) banks in the Block II AGC (`0o00`..`0o43`). */
export const AGC_FIXED_BANKS = 36;

/** Words per fixed-memory bank (`0o2000` octal = 1024 words). */
export const AGC_BANK_WORDS = 1024;

/** Total fixed-memory (rope) words (`AGC_FIXED_BANKS * AGC_BANK_WORDS` = 36,864 words). */
export const AGC_FIXED_WORDS = AGC_FIXED_BANKS * AGC_BANK_WORDS;

/**
 * Block II AGC octal I/O channel identifiers.
 * Matches Luminary 099 Block II hardware channel assignments.
 */
export const AgcChannelIds = {
  /** Lower accumulator L register mirror (octal 01). */
  CHAN_L: 0o1,
  /** Return address Q register mirror (octal 02). */
  CHAN_Q: 0o2,
  /** High-order hardware scaler (octal 03). */
  CHAN_HISCALAR: 0o3,
  /** Low-order hardware scaler (octal 04). */
  CHAN_LOSCALAR: 0o4,
  /** Pitch & Yaw RCS jet firing discretes, 8 jets (octal 05). */
  CHAN_PYJETS: 0o5,
  /** Roll RCS jet firing discretes, 8 jets (octal 06). */
  CHAN_ROLLJETS: 0o6,
  /** Fixed-memory superbank selection bits 5..7 (octal 07). */
  CHAN_SUPERBNK: 0o7,
  /** DSKY relay word output: 4-bit relay code + 2x5-bit digit codes + sign bit (octal 10). */
  CHAN_DSKY_OUT: 0o10,
  /** DSKY caution/status lamps output (octal 11). */
  CHAN_DSALMOUT: 0o11,
  /** DPS trim gimbal / CDU coarse-align & discrete commands (octal 12). */
  CHAN_GIMBAL_CMD: 0o12,
  /** Landing/Rendezvous radar activity and range-scale control (octal 13). */
  CHAN_RADAR_CTRL: 0o13,
  /** DPS throttle pulse-train & CDU drive control (octal 14). */
  CHAN_DPS_THROTTLE: 0o14,
  /** Main DSKY 5-bit keycode input channel (octal 15). */
  CHAN_DSKY_IN: 0o15,
  /** Discrete mode & guidance flags input (octal 30). */
  CHAN_MODE_FLAGS: 0o30,
  /** Hand controller (ACA / TTCA) discrete inputs (octal 31). */
  CHAN_HAND_CTRL: 0o31,
  /** DSKY PRO key and discrete input switches (octal 32). */
  CHAN_PROCEED: 0o32,
  /** Radar discrete status & data-good input flags (octal 33). */
  CHAN_RADAR_DATA: 0o33,
} as const;

/** Union of defined Block II AGC channel numbers. */
export type AgcChannelId = (typeof AgcChannelIds)[keyof typeof AgcChannelIds];

/** Block II AGC hardware interrupt identifiers. */
export type AgcInterruptId =
  | "T6RUPT"
  | "T5RUPT"
  | "T3RUPT"
  | "T4RUPT"
  | "KEYRUPT1"
  | "KEYRUPT2"
  | "UPRUPT"
  | "DOWNRUPT"
  | "RADARRUPT"
  | "HANDRUPT";

/** Complete architectural register file of the Block II AGC CPU. */
export interface AgcRegisters {
  /** 16-bit accumulator (bits 16..1 with overflow bit 16). */
  a: number;
  /** 15-bit lower accumulator / product-quotient register. */
  l: AgcWord;
  /** 16-bit return address register. */
  q: number;
  /** 12-bit program counter pointing to the next instruction address. */
  z: number;
  /** Erasable bank register (3-bit bank in bits 11..9). */
  eb: AgcWord;
  /** Fixed bank register (5-bit bank in bits 15..11). */
  fb: AgcWord;
  /** Both-banks register combining FB (bits 15..11) and EB (bits 3..1). */
  bb: AgcWord;
  /** Superbank select bits latched from channel 0o7. */
  superbank: AgcWord;
  /** Saved A register during interrupt service (erasable `0o0010`). */
  arupt: number;
  /** Saved L register during interrupt service (erasable `0o0011`). */
  lrupt: AgcWord;
  /** Saved Q register during interrupt service (erasable `0o0012`). */
  qrupt: number;
  /** Saved Z register during active interrupt service (erasable `0o0015`). */
  zrupt: number;
  /** Saved BB register during interrupt service (erasable `0o0016`). */
  bbrupt: AgcWord;
  /** Saved instruction (B) register during active interrupt service (erasable `0o0017`; `RESUME` is `INDEX 0o0017`). */
  brupt: AgcWord;
  /** True when the preceding instruction was EXTEND (0o00006). */
  extr: boolean;
  /** True when interrupts are inhibited via INHINT / active interrupt. */
  inhint: boolean;
  /** True while executing inside an interrupt service routine (before RESUME). */
  inrupt: boolean;
  /** Pending ones'-complement INDEX offset applied to the next instruction word. */
  indexVal: number;
  /** Total Memory Cycle Times (MCTs) executed since reset. */
  cycles: number;
}

/** Symbolic metadata for a single assembled instruction or word in fixed memory. */
export interface AgcSourceLocation {
  /** Flat fixed-memory word index (`bank * 0o2000 + offset`, `0`..`AGC_FIXED_WORDS - 1`). */
  address: number;
  /** Fixed bank number (`0o00`..`0o43`). */
  bank: number;
  /** 10-bit in-bank word offset (`0o0000`..`0o1777`). */
  offset: number;
  /** 12-bit CPU address (`0o2000`..`0o3777` switchable, `0o4000`..`0o7777` fixed-fixed banks 2–3). */
  cpuAddress: number;
  /** Optional symbolic label (e.g., `"P63SPOT"`, `"SERVICER"`, `"DAPEXEC"`). */
  label: string | null;
  /** Logical flight-software routine / log section name. */
  routine: string;
  /** Block II AGC assembly mnemonic (e.g., `"CA"`, `"AD"`, `"MP"`, `"TS"`, `"WRITE"`). */
  mnemonic: string;
  /** Formatted operand text (e.g., `"PIPAX"`, `"CHAN14"`, `"P64LOOP"`). */
  operand: string;
  /** Engineering comment describing the instruction's flight role. */
  comment: string;
}

/** Lookup tables mapping between ROM addresses, symbolic labels, and routine names. */
export interface AgcSourceMap {
  byAddress: Readonly<Record<number, AgcSourceLocation>>;
  byLabel: Readonly<Record<string, number>>;
  routines: readonly string[];
}

/** Assembled fixed-memory (rope) image loaded into the Block II AGC. */
export interface AgcRomImage {
  /** Image identifier (e.g., `"LUMINARY-099-PERILUNE"`). */
  name: string;
  /** Semantic / revision tag. */
  version: string;
  /** Flat 15-bit fixed-memory word array (36 banks x 1024 words = 36,864 words). */
  words: Uint16Array;
  /** Initial GOJAM / restart entry address (typically `0o4000`). */
  entryAddress: number;
  /** Source map for live disassembly and routine attribution. */
  sourceMap: AgcSourceMap;
}

/** Authentic 19-key Block II DSKY keypad identifiers. */
export type DskyKey =
  | "VERB"
  | "NOUN"
  | "0"
  | "1"
  | "2"
  | "3"
  | "4"
  | "5"
  | "6"
  | "7"
  | "8"
  | "9"
  | "PLUS"
  | "MINUS"
  | "CLR"
  | "PRO"
  | "KEY_REL"
  | "ENTR"
  | "RSET";

/** Single 5-digit signed electroluminescent register row on the DSKY (R1, R2, or R3). */
export interface DskyRegisterDisplay {
  sign: "+" | "-" | " ";
  /** Exactly 5 characters (`"0"`..`"9"` or `" "`). */
  digits: string;
}

/** Status and caution lamps on the Block II DSKY display panel. */
export interface DskyLamps {
  compActy: boolean;
  uplinkActy: boolean;
  noAtt: boolean;
  stby: boolean;
  keyRel: boolean;
  oprErr: boolean;
  temp: boolean;
  gimbalLock: boolean;
  prog: boolean;
  restart: boolean;
  tracker: boolean;
  alt: boolean;
  vel: boolean;
}

/** Complete decoded state of the Block II DSKY electroluminescent panel. */
export interface DskyState {
  /** 2-character PROG display (e.g., `"63"`, `"64"`, `"66"`, `"68"`, or `"  "`). */
  prog: string;
  /** 2-character VERB display (e.g., `"06"`, `"16"`, `"37"`, or `"  "`). */
  verb: string;
  /** 2-character NOUN display (e.g., `"68"`, `"64"`, `"43"`, or `"  "`). */
  noun: string;
  /** Register 1 (top 5-digit signed numeric row). */
  r1: DskyRegisterDisplay;
  /** Register 2 (middle 5-digit signed numeric row). */
  r2: DskyRegisterDisplay;
  /** Register 3 (bottom 5-digit signed numeric row). */
  r3: DskyRegisterDisplay;
  /** True when VERB/NOUN displays are flashing awaiting crew response. */
  verbNounFlash: boolean;
  /** Discrete caution/warning indicator lamps. */
  lamps: DskyLamps;
  /** Active program alarm code in octal numeric form (e.g. `0o1202`), or `null` if clear. */
  alarmCode: number | null;
  /** Cumulative number of program alarms latched during the run. */
  alarmCount: number;
}

/** Single executed instruction record in the AGC live execution trace ring buffer. */
export interface AgcTraceEntry {
  /** MCT cycle count at instruction fetch. */
  cycle: number;
  /** Flat fixed-memory address executed. */
  address: number;
  /** Raw 15-bit instruction word fetched. */
  word: AgcWord;
  /** Whether the instruction executed under EXTEND (`extr === true`). */
  extended: boolean;
  /** Disassembled Block II mnemonic. */
  mnemonic: string;
  /** Formatted operand string. */
  operand: string;
  /** Flight-software routine name at this address. */
  routine: string;
  /** Accumulator A value immediately after execution. */
  aAfter: number;
  /** Lower accumulator L value immediately after execution. */
  lAfter: AgcWord;
  /** Program counter Z immediately after execution. */
  zAfter: number;
  /** Memory Cycle Time cost of this instruction (typically 1..4 MCTs). */
  mctCost: number;
}

/** Timestamped write event on an AGC I/O channel. */
export interface AgcChannelWrite {
  cycle: number;
  channel: number;
  value: AgcWord;
  prevValue: AgcWord;
}

/** Snapshot of all I/O channels and recent channel writes. */
export interface AgcChannelSnapshot {
  /** Current 15-bit word value for each tracked channel ID. */
  values: Readonly<Record<number, AgcWord>>;
  /** Most recent channel write events in chronological order. */
  recentWrites: readonly AgcChannelWrite[];
}

/**
 * Hardware-incremented erasable memory counters (`0o0024`..`0o0060`), including
 * timers (`TIME1`..`TIME6`), IMU counters (`CDUX/Y/Z`, `PIPAX/Y/Z`),
 * radar range/velocity (`RNRAD` at `0o0046`), and DPS `THRUST` (`0o0055`).
 * In Block II hardware these are updated via cycle-stealing counter increments
 * (PINC / MINC / DINC) between instructions.
 */
export interface AgcHardwareCounters {
  /** TIME1 (`0o0025`): 10 ms mission clock low-order counter. */
  time1: AgcWord;
  /** TIME2 (`0o0024`): mission clock high-order counter incremented on TIME1 overflow. */
  time2: AgcWord;
  /** TIME3 (`0o0026`): WAITLIST task interrupt timer (overflow triggers T3RUPT). */
  time3: AgcWord;
  /** TIME4 (`0o0027`): DSKY/monitor interrupt timer (overflow triggers T4RUPT). */
  time4: AgcWord;
  /** TIME5 (`0o0030`): Digital Autopilot 100 ms timer (overflow triggers T5RUPT). */
  time5: AgcWord;
  /** TIME6 (`0o0031`): RCS fine 0.625 ms pulse timer (overflow triggers T6RUPT). */
  time6: AgcWord;
  /** PIPAX (`0o0037`): IMU X-axis velocity increment counter. */
  pipax: AgcWord;
  /** PIPAY (`0o0040`): IMU Y-axis velocity increment counter. */
  pipay: AgcWord;
  /** PIPAZ (`0o0041`): IMU Z-axis velocity increment counter. */
  pipaz: AgcWord;
  /** CDUX (`0o0032`): IMU outer gimbal angle counter. */
  cdux: AgcWord;
  /** CDUY (`0o0033`): IMU inner gimbal angle counter. */
  cduy: AgcWord;
  /** CDUZ (`0o0034`): IMU middle gimbal angle counter. */
  cduz: AgcWord;
  /** Landing Radar slant-range counter. */
  radarRng: AgcWord;
  /** Landing Radar Doppler velocity counter. */
  radarVel: AgcWord;
}

/** Active entry in the Luminary WAITLIST / Executive scheduler queue. */
export interface AgcWaitlistEntry {
  id: string;
  routine: string;
  address: number;
  /** Remaining 10 ms TIME3 ticks until dispatch. */
  ticksRemaining: number;
  /** Executive priority level (higher executes first). */
  priority: number;
  active: boolean;
}

/** Complete telemetry snapshot of the Block II AGC emitted to the observatory UI. */
export interface AgcSnapshot {
  registers: AgcRegisters;
  counters: AgcHardwareCounters;
  dsky: DskyState;
  channels: AgcChannelSnapshot;
  /** Recent instruction execution trace ring buffer. */
  trace: readonly AgcTraceEntry[];
  /** Scheduled WAITLIST / Executive tasks. */
  waitlist: readonly AgcWaitlistEntry[];
  /** Name of the currently executing flight-software routine. */
  currentRoutine: string;
  /** Source metadata for the current program counter, if mapped. */
  currentLocation: AgcSourceLocation | null;
  /** Executive CPU utilization percentage (0..100+%; >85% risks 1202/1201 overflow). */
  execLoadPct: number;
  /** Number of Executive Core Sets currently allocated (max 7/8 in Luminary 099). */
  coreSetsUsed: number;
  coreSetsMax: number;
  /** Number of Vector Accumulator (VAC) areas currently allocated (max 5 in Luminary 099). */
  vacUsed: number;
  vacMax: number;
  /** Cumulative BAILOUT / software restarts executed (e.g., following 1202/1201 alarms). */
  restartCount: number;
  /** Most recent program alarm octal code (e.g. `0o1202`), or `null`. */
  lastAlarmCode: number | null;
  /** Sample of erasable core words for the live memory inspector. */
  erasableSample: readonly AgcWord[];
}

/** IMU gyro torquing rate at 3,200 pulses/s (deg/s; 2^21 pulses per revolution). */
export const GYRO_TORQUE_RATE_DPS = (3_200 * 360) / 2 ** 21;

/** Minimum lead time before PDI ignition that Luminary P63 will accept (s). */
export const P63_MIN_LEAD_SEC = 45;
