import {
  AgcChannelIds,
  CSM_SPEC,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  type AgcSnapshot,
  type AscentRendezvousTelemetry,
  type CislunarTelemetry,
  type DapAxisPhasePlane,
  type DapPhasePlaneState,
  type KlumppState,
  type LandingLegState,
  type LandingRadarBeam,
  type LaunchVehicleTelemetry,
  type LvdcSnapshot,
  type MissionContinuityTelemetry,
  type MissionStageId,
  type RcsJetState,
  type ReentryTelemetry,
  type ReferenceFrameDescriptor,
  type VehicleState6Dof,
} from "../contracts";
import {
  agc15ToSigned,
  decodeAgc16,
  formatDistance,
  formatGet,
  formatMass,
  formatOctal,
  formatRadAsDeg,
  formatSigned,
  formatSpeed,
  formatThrust,
  safeFinite,
} from "./format";
import type { PopupContent, PopupTone } from "./observatoryPopupContext";
import { getStageUiMeta } from "./stageRegistry";

/* ============================================================================
 * AGC Core Inspector Popups
 * ============================================================================ */

export function buildAgcFlagPopup(
  flag: "EXTEND" | "INHINT" | "INRUPT",
  active: boolean
): PopupContent {
  const docs: Record<
    "EXTEND" | "INHINT" | "INRUPT",
    { title: string; what: string; read: string; on: string; off: string; tone: PopupTone }
  > = {
    EXTEND: {
      title: "EXTEND OPCODE PREFIX",
      what: "1-bit CPU latch set by the EXTEND (0o00006) instruction so the very next word decodes from the alternate extracode instruction table (like READ/WRITE I/O, MP, DV).",
      read: "Automatically clears after executing one extracode instruction.",
      on: "Next instruction will execute from the extended (extracode) ISA table.",
      off: "CPU is decoding standard basic Block II opcodes.",
      tone: "cyan",
    },
    INHINT: {
      title: "INHINT (INTERRUPT INHIBIT)",
      what: "Masks all hardware interrupts (TIME3–6, KEYRUPT, HANDRUPT) while critical multi-word erasable updates complete atomically.",
      read: "Set by INHINT and cleared by RELINT; brief assertion prevents ISR race conditions.",
      on: "Hardware interrupts are temporarily masked during an atomic critical section.",
      off: "Hardware interrupts are enabled and serviced normally.",
      tone: "amber",
    },
    INRUPT: {
      title: "INRUPT (IN INTERRUPT SERVICE)",
      what: "Indicates the Block II CPU is currently executing inside a hardware Interrupt Service Routine (ISR) with main registers saved in ARUPT/LRUPT/QRUPT/ZRUPT.",
      read: "Clears when the ISR executes RESUME to restore the interrupted user job.",
      on: "CPU is actively servicing a real-time hardware interrupt.",
      off: "CPU is running normal foreground Executive jobs.",
      tone: "violet",
    },
  };
  const d = docs[flag];
  return {
    category: "AGC CORE",
    title: d.title,
    badge: { label: active ? "HIGH" : "LOW", tone: active ? d.tone : "muted" },
    what: d.what,
    howToRead: d.read,
    now: active ? `${flag} = 1 (SET)` : `${flag} = 0 (CLEAR)`,
    means: active ? d.on : d.off,
    tone: active ? d.tone : "muted",
  };
}

export function buildAgcRegisterPopup(
  name: string,
  agc: AgcSnapshot,
  agcCyclesPerStep: number
): PopupContent {
  const r = agc.registers;
  const aInfo = decodeAgc16(r.a);
  const qInfo = decodeAgc16(r.q);
  const lSigned = agc15ToSigned(r.l);

  switch (name) {
    case "A":
      return {
        category: "AGC CORE",
        title: "REGISTER A (16-BIT ACCUMULATOR)",
        badge: {
          label: aInfo.overflow !== 0 ? "OVERFLOW" : "16-BIT",
          tone: aInfo.overflow !== 0 ? "amber" : "cyan",
        },
        what: "Primary 16-bit 1's-complement arithmetic accumulator (14 magnitude bits + 2 sign bits for hardware overflow detection).",
        howToRead:
          "Shown as 6 octal digits. When the top two sign bits disagree, the register is in positive (+1) or negative (−1) overflow.",
        now: `${formatOctal(r.a, 6)}  (signed ${aInfo.signed}${aInfo.overflow !== 0 ? `, OVF ${aInfo.overflow > 0 ? "+" : "−"}` : ""})`,
        means:
          aInfo.overflow !== 0
            ? "Accumulator holds a 16-bit overflow result ready for TS overflow correction."
            : "Accumulator holds a normal 15-bit range 1's-complement operand.",
        tone: aInfo.overflow !== 0 ? "amber" : "cyan",
      };
    case "L":
      return {
        category: "AGC CORE",
        title: "REGISTER L (LOWER ACCUMULATOR)",
        badge: { label: "15-BIT", tone: "cyan" },
        what: "15-bit lower half of double-precision arithmetic (MP product low word, DV remainder, and 28-bit double-precision math).",
        howToRead:
          "Pairs with A to form 28-bit double-precision numbers used in NAVINT position and velocity integration.",
        now: `${formatOctal(r.l, 5)}  (signed ${lSigned})`,
        means:
          "Holding low-order word for double-precision multiply/divide or 28-bit navigation math.",
        tone: "cyan",
      };
    case "Q":
      return {
        category: "AGC CORE",
        title: "REGISTER Q (RETURN ADDRESS)",
        badge: {
          label: qInfo.overflow !== 0 ? "OVERFLOW" : "16-BIT",
          tone: qInfo.overflow !== 0 ? "amber" : "cyan",
        },
        what: "16-bit subroutine return-address register automatically loaded by TC (Transfer Control) calls.",
        howToRead:
          "Subroutines return to their caller via TC Q (or RETURN). Also usable as a temporary 16-bit scratch register.",
        now: `${formatOctal(r.q, 6)}  (signed ${qInfo.signed})`,
        means: `Points to return address ${formatOctal(r.q & 0o7777, 4)} (or active scratch value).`,
        tone: qInfo.overflow !== 0 ? "amber" : "cyan",
      };
    case "Z":
      return {
        category: "AGC CORE",
        title: "REGISTER Z (PROGRAM COUNTER)",
        badge: { label: agc.currentRoutine, tone: "cyan" },
        what: "12-bit Program Counter holding the address of the next Block II instruction to fetch from Erasable or Fixed rope memory.",
        howToRead:
          "Addresses 0o2000–0o3777 fetch from the active Fixed Bank (FB); 0o4000–0o7777 fetch from fixed-fixed banks 2 & 3.",
        now: `0o${formatOctal(r.z, 4)}  (dec ${r.z})`,
        means: `Currently executing inside routine ${agc.currentRoutine}.`,
        tone: "cyan",
      };
    case "EB": {
      const bank = (r.eb >> 8) & 0o7;
      return {
        category: "AGC CORE",
        title: "REGISTER EB (ERASABLE BANK)",
        badge: { label: `BANK E${bank}`, tone: "cyan" },
        what: "Selects which of the eight 256-word erasable core-memory banks (E0–E7) is mapped into the switched window 0o1400–0o1777.",
        howToRead: "Bits 11–9 encode the active erasable bank number (0–7).",
        now: `${formatOctal(r.eb, 5)}  (Erasable Bank ${bank})`,
        means: `Switched erasable addresses 0o1400–0o1777 currently point to RAM Bank E${bank}.`,
        tone: "cyan",
      };
    }
    case "FB": {
      const fbank = (r.fb >> 10) & 0o37;
      return {
        category: "AGC CORE",
        title: "REGISTER FB (FIXED ROPE BANK)",
        badge: { label: `FB ${formatOctal(fbank, 2)}`, tone: "cyan" },
        what: "Selects which 1,024-word Fixed core-rope ROM bank is mapped into the switched program window 0o2000–0o3777.",
        howToRead:
          "Top 5 bits encode fixed bank 0o00–0o37 (extended up to 0o43 via Superbank CH07).",
        now: `${formatOctal(r.fb, 5)}  (Fixed Bank ${formatOctal(fbank, 2)})`,
        means: `Switched ROM window 0o2000–0o3777 currently maps rope bank ${formatOctal(fbank, 2)}.`,
        tone: "cyan",
      };
    }
    case "BB": {
      const fbank = (r.bb >> 10) & 0o37;
      const ebank = r.bb & 0o7;
      return {
        category: "AGC CORE",
        title: "REGISTER BB (BOTH BANKS)",
        badge: { label: `FB ${formatOctal(fbank, 2)} / EB ${ebank}`, tone: "cyan" },
        what: "Combined bank register mirroring FB (bits 15–11) and EB (bits 3–1) so a single instruction can switch both ROM and RAM banks.",
        howToRead: "Used by 2CADR / BBRUPT during cross-bank calls and interrupt context switches.",
        now: `${formatOctal(r.bb, 5)}  (FB ${formatOctal(fbank, 2)} / EB ${ebank})`,
        means: `Active combined bank context is Fixed Bank ${formatOctal(fbank, 2)} and Erasable Bank ${ebank}.`,
        tone: "cyan",
      };
    }
    case "SBNK":
      return {
        category: "AGC CORE",
        title: "SUPERBANK (CHANNEL 0o07)",
        badge: { label: formatOctal(r.superbank, 5), tone: "cyan" },
        what: "Hardware superbank bits extending Fixed Bank addressing beyond 32K words to access banks 0o40–0o43 in the 36,864-word rope ROM.",
        howToRead: "Only affects fixed banks 0o30–0o37 when superbank bit 7 is set.",
        now: `CH07 = ${formatOctal(r.superbank, 5)}`,
        means:
          (r.superbank & 0o100) !== 0
            ? "Upper superbank active (banks 0o40–0o43 addressable)."
            : "Standard lower rope bank range active.",
        tone: "cyan",
      };
    case "CYC":
      return {
        category: "AGC CORE",
        title: "TOTAL AGC CYCLES (MCT)",
        badge: { label: "85.3 kHz", tone: "cyan" },
        what: "Cumulative count of 11.7-microsecond Memory Cycle Times executed by the Block II CPU since scenario start.",
        howToRead:
          "1 second of mission time equals ~85,470 MCTs (~42,000 instructions per second on the real 1969 Block II AGC).",
        now: `${r.cycles.toLocaleString()} MCT`,
        means: `Equivalent to ~${(r.cycles * 11.7e-6).toFixed(2)} s of authentic Block II CPU execution.`,
        tone: "cyan",
      };
    default:
      return {
        category: "AGC CORE",
        title: "MCT PER PHYSICS STEP",
        badge: { label: `${agcCyclesPerStep} MCT`, tone: "cyan" },
        what: "Number of Block II Memory Cycle Times executed per deterministic closed-loop physics step.",
        howToRead:
          "At 40 Hz deterministic stepping (25 ms), each step executes ~2,136 MCTs so hardware timers and physics stay locked.",
        now: `${agcCyclesPerStep} MCT / step`,
        means: "CPU and 6-DOF vehicle physics are executing in deterministic cycle-exact lockstep.",
        tone: "cyan",
      };
  }
}

export function buildAgcExecPopup(
  kind: "LOAD" | "CORESETS" | "VACS" | "RESTARTS" | "LAST_ALARM" | "WAITLIST",
  agc: AgcSnapshot
): PopupContent {
  const load = safeFinite(agc.execLoadPct, 0);
  if (kind === "LOAD") {
    const tone: PopupTone = load >= 85 ? "crimson" : load >= 65 ? "amber" : "emerald";
    return {
      category: "AGC CORE",
      title: "EXECUTIVE CPU LOAD",
      badge: { label: `${load.toFixed(0)}%`, tone },
      what: "Percentage of available 85.3 kHz AGC CPU cycles consumed by active guidance jobs, DAP interrupts, and Rendezvous Radar cycle stealing.",
      howToRead:
        "Under 65% = emerald healthy; 65–85% = amber heavy load; >85% risks saturating Core Sets (1202 Executive Overflow).",
      now: `${load.toFixed(0)}% CPU UTILIZATION`,
      means:
        load >= 85
          ? "Near CPU saturation — Executive Overflow (1202/1201) imminent or active!"
          : load >= 65
            ? "Elevated Executive load — RR SLEW or heavy guidance computation active."
            : "Comfortable cycle headroom for active navigation, guidance, and DAP tasks.",
      tone,
    };
  }
  if (kind === "CORESETS") {
    const full = agc.coreSetsUsed >= agc.coreSetsMax;
    const tone: PopupTone = full
      ? "crimson"
      : agc.coreSetsUsed >= agc.coreSetsMax - 1
        ? "amber"
        : "cyan";
    return {
      category: "AGC CORE",
      title: "EXECUTIVE CORE SETS",
      badge: { label: `${agc.coreSetsUsed}/${agc.coreSetsMax}`, tone },
      what: "Fixed pool of 8 priority job control blocks in erasable RAM used by the Block II AGC cooperative multitasking Executive.",
      howToRead:
        "If all 8 Core Sets fill up when a new job is requested, the AGC raises Program Alarm 1202 and executes a BAILOUT warm restart.",
      now: `${agc.coreSetsUsed} of ${agc.coreSetsMax} Core Sets occupied`,
      means: full
        ? "Core Set table saturated — Alarm 1202 Executive Overflow condition!"
        : `${agc.coreSetsMax - agc.coreSetsUsed} vacant Core Set slot(s) remaining for incoming jobs.`,
      tone,
    };
  }
  if (kind === "VACS") {
    const full = agc.vacUsed >= agc.vacMax;
    const tone: PopupTone = full ? "crimson" : "cyan";
    return {
      category: "AGC CORE",
      title: "VECTOR ACCUMULATOR (VAC) AREAS",
      badge: { label: `${agc.vacUsed}/${agc.vacMax}`, tone },
      what: "Pool of 5 dedicated 44-word vector math workspaces allocated to jobs running Apollo's 3D vector/matrix Interpreter.",
      howToRead:
        "Exhausting all 5 VAC areas triggers Program Alarm 1201 (the second Apollo 11 alarm during P64 approach).",
      now: `${agc.vacUsed} of ${agc.vacMax} VAC workspaces active`,
      means: full
        ? "VAC pool exhausted — Alarm 1201 condition!"
        : `${agc.vacMax - agc.vacUsed} VAC workspace(s) free for vector guidance jobs.`,
      tone,
    };
  }
  if (kind === "RESTARTS") {
    const tone: PopupTone = agc.restartCount > 0 ? "amber" : "emerald";
    return {
      category: "AGC CORE",
      title: "BAILOUT WARM RESTARTS",
      badge: { label: String(agc.restartCount), tone },
      what: "Count of automatic AGC warm restart recoveries executed since scenario start.",
      howToRead:
        "Apollo's restart architecture preserves guidance state vectors and timer cadence, resuming critical flight control in milliseconds.",
      now: `${agc.restartCount} restart(s) recorded`,
      means:
        agc.restartCount > 0
          ? "AGC survived executive overload via warm restart with zero loss of navigation or attitude control."
          : "Zero restarts so far — uninterrupted Executive execution.",
      tone,
    };
  }
  if (kind === "LAST_ALARM") {
    const has = agc.lastAlarmCode !== null;
    const oct = has ? formatOctal(agc.lastAlarmCode!, 4) : "NONE";
    return {
      category: "AGC CORE",
      title: "LAST RECORDED PROGRAM ALARM",
      badge: { label: oct, tone: has ? "crimson" : "emerald" },
      what: "Most recent 4-digit octal fault code latched into the AGC's FAILREG alarm register.",
      howToRead: "0o1202 = Core Set overflow; 0o1201 = VAC overflow; NONE = clean run.",
      now: oct,
      means: has
        ? `Last latched alarm was ${oct}; flight software executed restart protection.`
        : "No program alarms have occurred during this run.",
      tone: has ? "crimson" : "emerald",
    };
  }
  return {
    category: "AGC CORE",
    title: "WAITLIST REAL-TIME SCHEDULER",
    badge: { label: `${agc.waitlist.length} QUEUED`, tone: "cyan" },
    what: "Time-ordered queue of short high-priority tasks scheduled off hardware timer TIME3 (10 ms ticks) — such as SERVICER, DAP, and radar reads.",
    howToRead:
      "Green dot marks the actively running task; TICKS shows 10 ms countdown until next execution; PRI shows task priority.",
    now:
      agc.waitlist.length > 0
        ? agc.waitlist.map((w) => `${w.routine}(${w.ticksRemaining})`).join(" · ")
        : "QUEUE IDLE",
    means:
      agc.waitlist.length > 0
        ? `${agc.waitlist.length} timed real-time routine(s) scheduled on TIME3.`
        : "No deferred real-time tasks pending.",
    tone: "cyan",
  };
}

export function buildAgcTracePopup(
  kind: "COMMENT" | "FOLLOW",
  agc: AgcSnapshot,
  autoScroll: boolean
): PopupContent {
  if (kind === "FOLLOW") {
    return {
      category: "AGC CORE",
      title: "TRACE AUTO-FOLLOW",
      badge: { label: autoScroll ? "FOLLOWING" : "LOCKED", tone: autoScroll ? "cyan" : "muted" },
      what: "Automatically scrolls the live opcode trace table to keep the newest executed Block II instruction in view.",
      howToRead:
        "Turn off FOLLOW to scroll up and inspect earlier instructions without jumping back to the bottom.",
      now: autoScroll ? "AUTO-SCROLL ON" : "MANUAL SCROLL",
      means: autoScroll
        ? "Opcode trace follows the live Program Counter."
        : "Scroll position frozen so you can read past opcodes.",
      tone: autoScroll ? "cyan" : "muted",
    };
  }
  const loc = agc.currentLocation;
  const full = loc
    ? `${formatOctal(loc.bank, 2)}:${formatOctal(loc.offset, 4)}${loc.label ? ` ${loc.label}` : ""} ; ${loc.comment}`
    : "No source comment mapped for current address.";
  return {
    category: "AGC CORE",
    title: "LIVE SOURCE-MAPPED INSTRUCTION",
    badge: { label: agc.currentRoutine, tone: "cyan" },
    what: "Maps the Block II CPU's current Bank:Offset address directly back to the original `.agc` assembly label and engineering comment.",
    howToRead:
      "Use STEP 1 CYC (.) in the top bar to walk line-by-line through the flight software's assembly logic.",
    now: loc
      ? `${formatOctal(loc.bank, 2)}:${formatOctal(loc.offset, 4)} ${loc.label || ""}`.trim()
      : "UNMAPPED",
    means: full,
    tone: "cyan",
  };
}

const CHANNEL_DOCS: Record<
  number,
  { title: string; what: string; read: string; decode: (v: number) => string }
> = {
  [AgcChannelIds.CHAN_PYJETS]: {
    title: "CH05 — PITCH & YAW RCS JETS",
    what: "8-bit output channel firing the descent/ascent pitch and yaw Reaction Control System thrusters directly from the DAP.",
    read: "Each lit amber LED corresponds to an active 445 N RCS thruster valve currently held open.",
    decode: (v) => {
      const count = v.toString(2).split("1").length - 1;
      return count > 0
        ? `${count} pitch/yaw RCS jet valve(s) actively firing right now.`
        : "All pitch/yaw RCS jets closed (coasting).";
    },
  },
  [AgcChannelIds.CHAN_ROLLJETS]: {
    title: "CH06 — ROLL RCS JETS",
    what: "Output channel controlling the roll-axis Reaction Control System thruster pairs.",
    read: "Lit amber LEDs indicate active roll torque pulses fired by the Digital Autopilot.",
    decode: (v) => {
      const count = v.toString(2).split("1").length - 1;
      return count > 0
        ? `${count} roll RCS jet valve(s) firing.`
        : "All roll RCS jets closed (coasting).";
    },
  },
  [AgcChannelIds.CHAN_DSKY_OUT]: {
    title: "CH10 — DSKY RELAY DISPLAY BUS",
    what: "15-bit multiplexed output channel driving every digit, sign, and relay matrix row on the cockpit DSKY.",
    read: "Bits 15–12 select the relay row; bits 10–1 encode two 5-bit seven-segment digit codes.",
    decode: (v) =>
      `Last relay latch word 0o${formatOctal(v, 5)} sent to DSKY electroluminescent digits.`,
  },
  [AgcChannelIds.CHAN_DSALMOUT]: {
    title: "CH11 — DSKY CAUTION & LAMP BUS",
    what: "Discrete hardware lamp channel controlling COMP ACTY, UPLINK, NO ATT, STBY, KEY REL, OPR ERR, and VN FLASH.",
    read: "Lit emerald bits directly illuminate corresponding lamps on the left Flight Deck DSKY.",
    decode: (v) =>
      v !== 0
        ? `Active DSKY indicator bitmask 0o${formatOctal(v, 5)}.`
        : "All CH11 discrete lamps dark.",
  },
  [AgcChannelIds.CHAN_GIMBAL_CMD]: {
    title: "CH12 — ENGINE GIMBAL / PROPULSION CMD",
    what: "Discrete drive bits slewing engine trim/TVC gimbal actuators (or commanding SPS/J-2 ignition & PTC flags in cislunar/return modes).",
    read: "Lit violet bits indicate active gimbal drive pulses or propulsion discrete commands.",
    decode: (v) =>
      v !== 0
        ? `Active gimbal/propulsion command word 0o${formatOctal(v, 5)}.`
        : "Engine gimbal & propulsion command bus holding steady.",
  },
  [AgcChannelIds.CHAN_RADAR_CTRL]: {
    title: "CH13 — LANDING RADAR CONTROL",
    what: "Command channel requesting Landing Radar range/velocity reads and antenna position shifts.",
    read: "Cyan bits pulse whenever SERVICER interrogates the 4-beam Landing Radar.",
    decode: (v) =>
      v !== 0 ? `Radar control word 0o${formatOctal(v, 5)} active.` : "Radar control bus idle.",
  },
  [AgcChannelIds.CHAN_DPS_THROTTLE]: {
    title: "CH14 — DPS ENGINE THROTTLE CMD",
    what: "Numeric/pulse output channel commanding the Descent Engine's throttle valve from 0% cutoff to 100% full thrust.",
    read: "Higher octal word commands deeper DPS thrust; read directly by the 6-DOF propulsion model.",
    decode: (v) =>
      v > 0
        ? `Commanding active DPS thrust word 0o${formatOctal(v, 5)}.`
        : "Commanding DPS throttle cutoff (0).",
  },
  [AgcChannelIds.CHAN_MODE_FLAGS]: {
    title: "CH30 — SPACECRAFT MODE FLAGS",
    what: "Input status channel reporting flight switches, contact-light state, and PGNS/manual authority discretes to the AGC.",
    read: "Read by the AGC to detect contact light, engine arm, and manual override switches.",
    decode: (v) => `Spacecraft discrete input flags 0o${formatOctal(v, 5)}.`,
  },
  [AgcChannelIds.CHAN_HAND_CTRL]: {
    title: "CH31 — ACA HAND CONTROLLER INPUT",
    what: "Input channel carrying rotational stick deflections (Pitch/Roll/Yaw) and ROD ±1 clicks from the cockpit to the AGC.",
    read: "Zero in AUTO mode; lights violet whenever manual stick/keyboard flight inputs are commanded.",
    decode: (v) =>
      v !== 0
        ? `Manual hand-controller input active (0o${formatOctal(v, 5)}).`
        : "Hand controller centered (neutral).",
  },
  [AgcChannelIds.CHAN_PROCEED]: {
    title: "CH32 — DSKY PROCEED DISCRETE",
    what: "Dedicated hardware input channel wired to the DSKY PRO key and crew discrete flags.",
    read: "Bits toggle when PRO is pressed or crew confirmation flags assert.",
    decode: (v) => `Discrete input word 0o${formatOctal(v, 5)}.`,
  },
  [AgcChannelIds.CHAN_RADAR_DATA]: {
    title: "CH33 — LANDING RADAR DATA GOOD",
    what: "Input status channel reporting Landing Radar power, range lock, velocity lock, and antenna position.",
    read: "When Data Good bits assert, SERVICER blends Landing Radar altitude & velocity into AGC navigation.",
    decode: (v) =>
      v !== 0
        ? `Radar status discretes 0o${formatOctal(v, 5)} active.`
        : "Radar data discretes clear.",
  },
};

export function buildAgcChannelPopup(
  id: number,
  tag: string,
  label: string,
  val: number
): PopupContent {
  const doc = CHANNEL_DOCS[id];
  return {
    category: "AGC CORE",
    title: doc?.title ?? `${tag} — ${label}`,
    badge: { label: `0o${formatOctal(val, 5)}`, tone: val !== 0 ? "cyan" : "muted" },
    what:
      doc?.what ??
      "15-bit Block II AGC hardware I/O channel crossing the strict computer-to-spacecraft boundary.",
    howToRead: doc?.read ?? "15 LEDs ordered MSB (bit 15, left) to LSB (bit 1, right).",
    now: `${tag} ${label} = 0o${formatOctal(val, 5)} (bin ${val.toString(2).padStart(15, "0")})`,
    means: doc ? doc.decode(val) : "Live 15-bit hardware channel state.",
    tone: val !== 0 ? "cyan" : "muted",
  };
}

const COUNTER_DOCS: Record<string, { what: string; read: string }> = {
  TIME1: {
    what: "Low 15-bit master mission elapsed timer (10 ms/LSB, overflows every 163.84 s into TIME2).",
    read: "Increments continuously at 100 Hz.",
  },
  TIME2: {
    what: "High 15-bit master mission elapsed timer incremented on each TIME1 overflow.",
    read: "Combined with TIME1 gives a ~74-day mission clock.",
  },
  TIME3: {
    what: "10 ms countdown timer triggering T3RUPT to wake the WAITLIST real-time task scheduler.",
    read: "Overflows at 0o40000 to fire the next WAITLIST task.",
  },
  TIME4: {
    what: "10 ms hardware timer driving T4RUPT for DSKY display refresh and status polling.",
    read: "Periodic interrupt keeping the DSKY responsive.",
  },
  TIME5: {
    what: "10 ms Digital Autopilot timer firing T5RUPT to compute the 3-axis phase-plane law.",
    read: "Runs at ~10 Hz to decide RCS jet firings.",
  },
  TIME6: {
    what: "Fine 0.625 ms RCS thruster pulse-duration timer firing T6RUPT to shut off jets precisely.",
    read: "Enables minimum-impulse 14 ms thruster firings.",
  },
  CDUX: {
    what: "Coupling Data Unit X — 15-bit digital encoder for the IMU Outer Gimbal angle.",
    read: "Updated automatically by hardware counter pulses as the spacecraft rotates.",
  },
  CDUY: {
    what: "Coupling Data Unit Y — 15-bit digital encoder for the IMU Inner Gimbal angle.",
    read: "Tracks inertial attitude angle around the Y gimbal.",
  },
  CDUZ: {
    what: "Coupling Data Unit Z — 15-bit digital encoder for the IMU Middle Gimbal angle.",
    read: "Values near ±70° trigger GIMBAL LOCK warning.",
  },
  PIPAX: {
    what: "Pulsed Integrating Pendulous Accelerometer X counter — accumulates ΔV pulses along inertial X.",
    read: "Read and zeroed by navigation routines every cycle to integrate sensed velocity.",
  },
  PIPAY: {
    what: "PIPA Y accelerometer counter — accumulates ΔV pulses along inertial Y.",
    read: "Directly measures non-gravitational thrust and aerodynamic drag acceleration.",
  },
  PIPAZ: {
    what: "PIPA Z accelerometer counter — accumulates ΔV pulses along inertial Z.",
    read: "Integrated with local gravity in navigation to track position and velocity.",
  },
  RNRAD: {
    what: "Landing Radar slant-range counter register loaded directly from the radar altimeter.",
    read: "Provides terrain-relative range updates once LR locks.",
  },
  RNVEL: {
    what: "Landing Radar Doppler velocity counter register loaded from the 3 velocity beams.",
    read: "Used by SERVICER to damp inertial velocity drift.",
  },
};

export function buildAgcCounterPopup(name: string, val: number): PopupContent {
  const doc = COUNTER_DOCS[name] ?? {
    what: "Block II AGC hardware counter incremented autonomously by cycle-stealing pulses.",
    read: "Displayed as 15-bit octal word.",
  };
  return {
    category: "AGC CORE",
    title: `HARDWARE COUNTER ${name}`,
    badge: { label: `0o${formatOctal(val, 5)}`, tone: "cyan" },
    what: doc.what,
    howToRead: doc.read,
    now: `${name} = 0o${formatOctal(val, 5)} (signed ${agc15ToSigned(val)})`,
    means:
      "Live memory-mapped hardware counter shared between the spacecraft interface and AGC CPU.",
    tone: "cyan",
  };
}

export function buildErasableWordPopup(addr: number, word: number, changed: boolean): PopupContent {
  return {
    category: "AGC CORE",
    title: `ERASABLE CORE RAM 0o${formatOctal(addr, 4)}`,
    badge: { label: changed ? "MODIFIED" : "CORE RAM", tone: changed ? "cyan" : "muted" },
    what: "Live 15-bit magnetic ferrite core memory cell inside the AGC's 2,048-word erasable RAM.",
    howToRead:
      "Cells flash bright cyan whenever their octal word changed on the most recent telemetry snapshot.",
    now: `Addr 0o${formatOctal(addr, 4)} = 0o${formatOctal(word, 5)}  (signed ${agc15ToSigned(word)})`,
    means: changed
      ? "This RAM address was actively written by the AGC on the latest update."
      : "Holding steady state variable or register value in magnetic core memory.",
    tone: changed ? "cyan" : "muted",
  };
}

/* ============================================================================
 * DAP & Guidance Inspector Popups
 * ============================================================================ */

export function buildDapFlagPopup(
  kind: "DEADBAND" | "MIN_IMP",
  dap: DapPhasePlaneState
): PopupContent {
  if (kind === "DEADBAND") {
    return {
      category: "GUIDANCE",
      title: "DAP ATTITUDE DEADBAND",
      badge: {
        label: dap.wideDeadband ? "WIDE DB" : "TIGHT DB",
        tone: dap.wideDeadband ? "amber" : "cyan",
      },
      what: "Sets how far the spacecraft's attitude error (e) may drift before the Digital Autopilot fires RCS thrusters to correct it.",
      howToRead:
        "TIGHT DB (~0.3°–1°) gives crisp powered-burn and entry steering; WIDE DB (~5°) saves RCS propellant during coasting.",
      now: dap.wideDeadband ? "WIDE DEADBAND" : "TIGHT DEADBAND",
      means: dap.wideDeadband
        ? "Conserving RCS propellant with a wider free-drift corridor."
        : "Holding tight attitude precision for active thrust vectoring or lifting entry bank control.",
      tone: dap.wideDeadband ? "amber" : "cyan",
    };
  }
  return {
    category: "GUIDANCE",
    title: "MINIMUM-IMPULSE RCS MODE",
    badge: {
      label: dap.minImpulseMode ? "ACTIVE" : "NORMAL",
      tone: dap.minImpulseMode ? "violet" : "muted",
    },
    what: "Fires ultra-short 14 ms RCS thruster bursts timed by TIME6 to make tiny attitude nudges without overshooting.",
    howToRead: "Prevents limit-cycle chatter and conserves hypergolic RCS propellant.",
    now: dap.minImpulseMode ? "MIN-IMPULSE ACTIVE" : "PROPORTIONAL PULSE",
    means: dap.minImpulseMode
      ? "DAP is using minimum-impulse pulses for precision attitude trim."
      : "DAP is computing full-duration phase-plane burn times.",
    tone: dap.minImpulseMode ? "violet" : "muted",
  };
}

export function buildPhasePlanePopup(plane: DapAxisPhasePlane): PopupContent {
  const e = safeFinite(plane.current.angleErrorDeg, 0);
  const edot = safeFinite(plane.current.rateErrorDegPerSec, 0);
  const fire = plane.current.firing;
  const jetLabel = fire === 1 ? "+JET FIRING" : fire === -1 ? "−JET FIRING" : "COASTING";
  const tone: PopupTone = fire === 1 ? "amber" : fire === -1 ? "cyan" : "emerald";
  return {
    category: "GUIDANCE",
    title: `DAP ${plane.axis} PHASE-PLANE PORTRAIT`,
    badge: { label: jetLabel, tone },
    what: `Apollo's famous 2D bang-bang control law plotting ${plane.axis} angle error (e, horizontal) against angular rate error (ė, vertical).`,
    howToRead:
      "Dashed vertical lines mark the ±deadband; violet/cyan parabolas are braking curves. Outside the curves, RCS jets fire to drive the dot back inside to coast.",
    now: `e = ${formatSigned(e, 2)}° · ė = ${formatSigned(edot, 2)}°/s · DB ±${plane.deadbandDeg.toFixed(1)}°`,
    means:
      fire !== 0
        ? `Operating point crossed the switching parabola — firing ${fire > 0 ? "positive" : "negative"} RCS jets to arrest error.`
        : "Operating point sits safely inside the deadband corridor — coasting with zero RCS fuel burn.",
    tone,
  };
}

/* ============================================================================
 * IBM Saturn V LVDC & ST-124M Guidance Popups
 * ============================================================================ */

export function buildLvdcPopup(
  kind: "OVERVIEW" | "STEERING" | "DISCRETES",
  lvdc: LvdcSnapshot,
  stageId: MissionStageId = "LAUNCH_TLI"
): PopupContent {
  const isTli = stageId === "CISLUNAR_LOI" || lvdc.mode === "TLI_IGM";
  const isPrimary = lvdc.authority === "LVDC_PRIMARY";

  if (kind === "OVERVIEW") {
    const tone: PopupTone = isPrimary ? "cyan" : "amber";
    return {
      category: "GUIDANCE",
      title: "IBM SATURN V LVDC & ST-124M PLATFORM",
      badge: { label: isPrimary ? "LVDC PRIMARY" : "CMC BACKUP", tone },
      what: "Triple-modular-redundant IBM Launch Vehicle Digital Computer inside the Saturn V Instrument Unit ring, driven by its own Bendix ST-124M stabilized inertial platform (completely independent of the Apollo CMC IMU).",
      howToRead:
        "Inspect live LVDC major mode, compute cycle count, ST-124M inertial speed & altitude, and active authority (LVDC PRIMARY in AUTO vs CMC BACKUP in MANUAL).",
      now: `${lvdc.majorModeLabel} · CYC ${Math.trunc(safeFinite(lvdc.cycleCount, 0)).toLocaleString()} · ST-124M ${formatSpeed(lvdc.navSpeedMps)} / ${formatDistance(lvdc.navAltitudeM)}`,
      means: isPrimary
        ? isTli
          ? "IBM LVDC holds primary steering & SECO-2 cutoff command for the S-IVB J-2 TLI burn while Block II CMC monitors in P15."
          : "IBM LVDC holds primary steering & staging command across the Saturn V booster while Block II CMC monitors in P11."
        : "Pilot manual override active — Block II CMC BACKUP is steering the engine gimbals while IBM LVDC tracks in standby.",
      tone,
    };
  }

  if (kind === "STEERING") {
    const vg = safeFinite(lvdc.velocityToGoMps, 0);
    const tgo = safeFinite(lvdc.timeToCutoffSec, 0);
    const tone: PopupTone = isPrimary ? "cyan" : "amber";
    return {
      category: "GUIDANCE",
      title: "LVDC IGM STEERING & TVC GIMBAL COMMAND",
      badge: { label: `VG ${Math.round(vg)} m/s`, tone },
      what: isTli
        ? "Saturn V Instrument Unit Iterative Guidance Mode (IGM) steering the S-IVB J-2 engine along the translunar injection vector (target VG = 3,158.6 m/s) to SECO-2."
        : "Saturn V tilt-arrest pitch program (S-IC) and closed-loop Iterative Guidance Mode (S-II / S-IVB) computing attitude commands, Velocity-to-Go (VG), Time-to-Cutoff (TGO), and hydraulic TVC gimbal deflections.",
      howToRead:
        "Watch VG and TGO count down toward 0 at SECO-1 (185.2 km parking orbit) or SECO-2 (TLI cutoff); TVC pitch/yaw commands deflect the outboard F-1 / J-2 nozzles.",
      now: `IGM P/Y/R ${formatSigned(lvdc.igmPitchCmdDeg, 1)}° / ${formatSigned(lvdc.igmYawCmdDeg, 1)}° / ${formatSigned(lvdc.igmRollCmdDeg, 1)}° · TVC ${formatRadAsDeg(lvdc.gimbalPitchCmdRad, 2)} / ${formatRadAsDeg(lvdc.gimbalYawCmdRad, 2)} · TGO ${tgo.toFixed(1)} s`,
      means:
        vg > 5
          ? `${isPrimary ? "LVDC PRIMARY" : "LVDC STANDBY"} computing IGM steering with ${Math.round(vg)} m/s VG and ${tgo.toFixed(1)} s remaining to cutoff.`
          : "Velocity-to-go nulled — engine cutoff criteria satisfied.",
      tone,
    };
  }

  const f = lvdc.discreteFlags;
  const asserted: string[] = [];
  if (f.holdDownRelease) asserted.push("HOLD-DOWN");
  if (f.centerEngineCutoff) asserted.push("IECO/CECO");
  if (f.stageSepArm) asserted.push("STAGE SEP");
  if (f.interstageJettison) asserted.push("INTERSTAGE");
  if (f.lesJettison) asserted.push("LES");
  if (f.engineCutoff) asserted.push("SECO");
  const tone: PopupTone = asserted.length > 0 ? "amber" : "muted";
  return {
    category: "GUIDANCE",
    title: "LVDC SWITCH SELECTOR IU DISCRETES",
    badge: { label: asserted.length > 0 ? `${asserted.length} ACTIVE` : "STANDBY", tone },
    what: "Hardware discrete relay outputs issued by the Saturn V Instrument Unit Switch Selector to release pad hold-down arms, cut off inboard center engines (IECO/CECO), arm stage separation, jettison the interstage & LES, and command SECO.",
    howToRead:
      "Illuminated chips show discrete commands currently asserted or latched by the IBM LVDC during powered flight.",
    now: asserted.length > 0 ? asserted.join(" · ") : "ALL IU DISCRETES CLEAR",
    means:
      asserted.length > 0
        ? `IU Switch Selector has asserted: ${asserted.join(", ")}.`
        : "No staging or cutoff discretes currently asserted — steady powered flight.",
    tone,
  };
}

export function buildKlumppPopup(
  kind: "PROGRAM" | "THROTTLE" | "STATE" | "LPD",
  klumpp: KlumppState,
  vehicle: VehicleState6Dof,
  stageId: MissionStageId = "POWERED_DESCENT",
  lvdc: LvdcSnapshot | null = null,
  frame?: ReferenceFrameDescriptor
): PopupContent {
  const { capabilities } = getStageUiMeta(stageId);
  const isCislunar = capabilities.hasCislunar;
  const isAscent = capabilities.hasLaunchStaging;
  const isLunarAscent = capabilities.hasAscent;
  const isReentry = capabilities.hasReentry;
  if (kind === "PROGRAM") {
    const tgoSec = safeFinite(klumpp.tgoSec, 0);
    if (isReentry) {
      return {
        category: "GUIDANCE",
        title: "CMC P40 TEI & P61–P67 ENTRY GUIDANCE",
        badge: {
          label: `P${klumpp.program} · TGO ${tgoSec.toFixed(1)}s`,
          tone: "violet",
        },
        what: "Block II CMC Colossus (COLOSSUS-249) executing 100% primary closed-loop guidance across P30/P40 far-side TEI & MCC-5, P00 Transearth Coast, P61/P62 SM separation, and P63–P67 lifting atmospheric entry via 12-jet CM-RCS bank reversals.",
        howToRead:
          "P40 fires AJ10-137 SPS for lunar escape; P61/P62 separate the Service Module; P63 senses 0.05 G at 400,000 ft EI; P64/P67 roll CM-107's bank angle to hold peak G near ~6.5 G and guide onto USS Hornet (CV-12).",
        now: `Program P${klumpp.program} · TGO ${tgoSec.toFixed(1)} s`,
        means:
          tgoSec > 10
            ? `Block II CMC Colossus guiding active Program P${klumpp.program} with ${tgoSec.toFixed(0)} s remaining.`
            : `Completing active Program P${klumpp.program} milestone or phase transition.`,
        tone: "violet",
      };
    }
    if (isLunarAscent) {
      return {
        category: "GUIDANCE",
        title: "LGC P12 ASCENT & P32–P35 RENDEZVOUS GUIDANCE",
        badge: {
          label: `P${klumpp.program} · TGO ${tgoSec.toFixed(1)}s`,
          tone: "emerald",
        },
        what: "Block II LGC Luminary (LUMINARY-099-PERILUNE) executing 100% primary closed-loop guidance across P12 Powered Ascent and the P32–P35 Coelliptic Rendezvous (CSI, CDH, 26.6° TPI intercept and its corrections). It navigates by accelerometers and rendezvous radar. The crew flies braking and docking by hand.",
        howToRead:
          "P12 guides RS-18 APS insertion into ~16.7 × 87 km lunar orbit; P32 CSI and P33 CDH put Eagle on a level path below Columbia; P34 aims the intercept when Columbia stands 26.6° up; P35 corrects it on the way.",
        now: `Program P${klumpp.program} · TGO ${tgoSec.toFixed(1)} s`,
        means:
          tgoSec > 10
            ? `Block II LGC Luminary guiding active Program P${klumpp.program} with ${tgoSec.toFixed(0)} s remaining.`
            : `Completing active Program P${klumpp.program} burn cutoff or phase transition.`,
        tone: "emerald",
      };
    }
    if (isCislunar) {
      const lvdcActive = lvdc !== null && lvdc.authority !== "DETACHED";
      return {
        category: "GUIDANCE",
        title: lvdcActive ? "CMC P15 TLI MONITOR (BACKUP)" : "CMC P20 / P40 PRIMARY GUIDANCE",
        badge: {
          label: `P${klumpp.program} · TGO ${tgoSec.toFixed(1)}s`,
          tone: "cyan",
        },
        what: lvdcActive
          ? "Block II CMC Colossus (COLOSSUS-249) executing Program 15 TLI Monitor on its own IMU while IBM LVDC steers the S-IVB J-2 burn — ready to take over as CMC BACKUP in MANUAL only while P15 is running."
          : "Block II CMC Colossus (COLOSSUS-249) flying the spacecraft after LVDC detachment: P20 turns the crew's hand controller inputs into jet firings for docking, then P00 Translunar Coast/PTC, and P40 SPS MCC / LOI-1 retrograde capture.",
        howToRead: lvdcActive
          ? "Compare CMC P15 Vgo and IMU tracking here against the IBM LVDC / ST-124M panel above; after SECO-2 separation, LVDC detaches and CMC becomes primary."
          : "During P40 LOI-1, Vgo counts down to 0 m/s while CMC Colossus steers the AJ10-137 SPS gimbal to capture CSM+LM into lunar orbit.",
        now: `Program P${klumpp.program} · TGO ${tgoSec.toFixed(1)} s${lvdc?.authority === "DETACHED" ? " · LVDC DETACHED" : ""}`,
        means: lvdcActive
          ? lvdc.authority === "CMC_BACKUP"
            ? "CMC BACKUP override active — Block II CMC Colossus is steering the S-IVB stack directly."
            : "CMC Colossus P15 monitoring the LVDC-steered S-IVB TLI burn on its own IMU."
          : tgoSec > 10
            ? `Block II CMC Colossus executing primary Program P${klumpp.program} across Earth–Moon 3-body space.`
            : "Completing active CMC burn cutoff or phase transition.",
        tone: "cyan",
      };
    }
    if (isAscent) {
      const isBackupActive = lvdc?.authority === "CMC_BACKUP";
      return {
        category: "GUIDANCE",
        title: "P11 / IGM ASCENT GUIDANCE (CMC MONITOR)",
        badge: {
          label: `P${klumpp.program} · TGO ${tgoSec.toFixed(1)}s`,
          tone: isBackupActive ? "amber" : "cyan",
        },
        what: "Block II CMC Colossus (COLOSSUS-249) running Program 11 Earth Orbit Insertion Monitor on its independent Apollo IMU while IBM's Saturn V LVDC steers S-IC tilt and S-II/S-IVB IGM — standing ready to steer as CMC BACKUP in MANUAL.",
        howToRead:
          "Compare CMC P11 state tracking here against the IBM LVDC / ST-124M panel above. Switching to MANUAL transfers Saturn V steering authority from LVDC PRIMARY to CMC BACKUP.",
        now: `Program P${klumpp.program} · TGO ${tgoSec.toFixed(1)} s · ${isBackupActive ? "CMC BACKUP ACTIVE" : "MONITORING LVDC"}`,
        means: isBackupActive
          ? "Manual override active — Block II CMC Colossus is actively steering Saturn V as CMC BACKUP."
          : tgoSec > 10
            ? `CMC P11 monitoring LVDC-steered Saturn V ascent with ${tgoSec.toFixed(0)} s remaining to orbital insertion.`
            : "Monitoring final LVDC orbital insertion cutoff (SECO-1).",
        tone: isBackupActive ? "amber" : "cyan",
      };
    }
    return {
      category: "GUIDANCE",
      title: "KLUMPP POLYNOMIAL GUIDANCE",
      badge: {
        label: `P${klumpp.program} · TGO ${tgoSec.toFixed(1)}s`,
        tone: "cyan",
      },
      what: "Allan Klumpp's quartic powered-descent guidance law computing the exact 3D acceleration vector needed to reach the next gate at Time-To-Go (TGO).",
      howToRead:
        "As TGO counts down toward zero, Eagle smoothly transitions from P63 Braking → P64 Approach → P65/P66 Touchdown.",
      now: `Program P${klumpp.program} · TGO ${tgoSec.toFixed(1)} s`,
      means:
        tgoSec > 10
          ? `Guiding along a continuous polynomial arc with ${tgoSec.toFixed(0)} s left in this phase.`
          : "Approaching phase gate boundary — preparing smooth transition to the next landing program.",
      tone: "cyan",
    };
  }
  if (kind === "THROTTLE") {
    const cmd = safeFinite(klumpp.commandedThrottle, 0) * 100;
    const act = safeFinite(vehicle.dps.throttleActual, 0) * 100;
    const diff = Math.abs(cmd - act);
    return {
      category: "GUIDANCE",
      title: "DPS THROTTLE CMD vs ACTUAL",
      badge: { label: `${act.toFixed(0)}% ACT`, tone: "amber" },
      what: "Compares Klumpp's commanded throttle (cyan bar) against physical engine response (amber bar) including valve slew lag.",
      howToRead:
        "Small transient gaps appear when throttle steps rapidly; steady alignment means propulsion is tracking guidance.",
      now: `CMD ${cmd.toFixed(1)}% · ACTUAL ${act.toFixed(1)}%`,
      means:
        diff < 2.5
          ? "Physical DPS engine thrust closely matches AGC throttle command."
          : "Engine throttle actuator is actively slewing to meet the new AGC command.",
      tone: "amber",
    };
  }
  if (kind === "STATE") {
    const eErr = vehicle.positionEnuM[0] - klumpp.targetPosEnuM[0];
    const nErr = vehicle.positionEnuM[1] - klumpp.targetPosEnuM[1];
    const horizErr = Math.hypot(eErr, nErr);
    if (isReentry) {
      const isInertial =
        (frame ?? getStageUiMeta(stageId).descriptor.frame).kind === "BODY_INERTIAL";
      const zErr = vehicle.positionEnuM[2] - klumpp.targetPosEnuM[2];
      const posErr3d = Math.hypot(eErr, nErr, zErr);
      const dvx = vehicle.velocityEnuMps[0] - klumpp.targetVelEnuMps[0];
      const dvy = vehicle.velocityEnuMps[1] - klumpp.targetVelEnuMps[1];
      const dvz = vehicle.velocityEnuMps[2] - klumpp.targetVelEnuMps[2];
      const velErr3d = Math.hypot(dvx, dvy, dvz);
      return {
        category: "GUIDANCE",
        title: isInertial
          ? "CMC ECI RETURN STATE VECTOR & TEI TARGET"
          : "CMC PACIFIC RECOVERY ENU ENTRY STATE",
        badge: {
          label: isInertial ? `ECI · P${klumpp.program}` : `ENU · P${klumpp.program}`,
          tone: "violet",
        },
        what: isInertial
          ? "Live Earth-Centered Inertial (ECI) X/Y/Z position, velocity, and guidance steering acceleration tracked by Block II CMC Colossus across TEI, Transearth Coast, MCC-5, and SM jettison."
          : "Live Pacific Recovery Zone East/North/Up (ENU) position, velocity, and aerodynamic/guidance acceleration anchored to USS Hornet (CV-12) from Entry Interface through Pacific splashdown.",
        howToRead: isInertial
          ? "CMD ACC (violet) reflects active AJ10-137 SPS TEI/MCC-5 acceleration; zero during ballistic 3-body Transearth Coast."
          : "E/N/U coordinates close directly onto the Pacific Recovery Zone beacon as lifting bank reversals and ELS chutes bring CM-107 to splashdown.",
        now: isInertial
          ? `Pos [${formatDistance(vehicle.positionEnuM[0])}, ${formatDistance(vehicle.positionEnuM[1])}, ${formatDistance(vehicle.positionEnuM[2])}] · Δr ${formatDistance(posErr3d)} · Δv ${formatSpeed(velErr3d)}`
          : `Horiz offset ${formatDistance(horizErr)} · Vz ${formatSigned(vehicle.velocityEnuMps[2], 1)} m/s`,
        means:
          "Block II CMC Colossus navigates seamlessly from Earth-Centered Inertial (ECI) transearth flight into Pacific Recovery ENU atmospheric entry.",
        tone: "violet",
      };
    }
    if (isCislunar) {
      return {
        category: "GUIDANCE",
        title: "CMC ECI STATE VECTOR & BURN STEERING",
        badge: { label: `P${klumpp.program}`, tone: "cyan" },
        what: "Live Earth-Centered Inertial (ECI) position, velocity, and guidance acceleration vector tracked by Block II CMC Colossus on its own IMU during S-IVB TLI (P15 Monitor) and primary CSM flight (P20/P00/P40).",
        howToRead:
          "CMD ACC (violet) reflects active J-2 TLI or SPS LOI-1 burn acceleration; zero during ballistic 3-body coast.",
        now: `Pos [${formatDistance(vehicle.positionEnuM[0])}, ${formatDistance(vehicle.positionEnuM[1])}, ${formatDistance(vehicle.positionEnuM[2])}]`,
        means:
          "Block II CMC Colossus integrates its own IMU PIPA pulses continuously — monitoring LVDC during TLI and commanding TD&E, Coast, and LOI-1 directly after SECO-2.",
        tone: "cyan",
      };
    }
    if (isLunarAscent) {
      const isMci = (frame ?? getStageUiMeta(stageId).descriptor.frame).kind === "BODY_INERTIAL";
      const zErr = vehicle.positionEnuM[2] - klumpp.targetPosEnuM[2];
      const posErr3d = Math.hypot(eErr, nErr, zErr);
      const dvx = vehicle.velocityEnuMps[0] - klumpp.targetVelEnuMps[0];
      const dvy = vehicle.velocityEnuMps[1] - klumpp.targetVelEnuMps[1];
      const dvz = vehicle.velocityEnuMps[2] - klumpp.targetVelEnuMps[2];
      const velErr3d = Math.hypot(dvx, dvy, dvz);
      return {
        category: "GUIDANCE",
        title: isMci
          ? "LGC MCI STATE VECTOR & RENDEZVOUS TARGET"
          : "LGC P12 / RENDEZVOUS TARGET vs ACTUAL STATE",
        badge: {
          label: isMci ? `MCI · P${klumpp.program}` : `P${klumpp.program}`,
          tone: "emerald",
        },
        what: isMci
          ? "Live Moon-Centered Inertial (MCI) X/Y/Z position, velocity, and commanded acceleration comparing LM-5 Eagle Ascent Stage against the active P32–P35 rendezvous target computed by Block II LGC Luminary."
          : "Live Tranquility Base ENU position, velocity, and commanded acceleration comparing LM-5 Eagle Ascent Stage against the active P12 powered ascent insertion target computed by Block II LGC Luminary.",
        howToRead:
          "CMD ACC (violet) shows active RS-18 APS or RCS burn steering; zero during ballistic lunar orbit coast between CSI, CDH, and TPI.",
        now: isMci
          ? `Pos [${formatDistance(vehicle.positionEnuM[0])}, ${formatDistance(vehicle.positionEnuM[1])}, ${formatDistance(vehicle.positionEnuM[2])}] · Δr ${formatDistance(posErr3d)} · Δv ${formatSpeed(velErr3d)}`
          : `Horiz offset ${formatDistance(horizErr)} · Vz ${formatSigned(vehicle.velocityEnuMps[2], 1)} vs tgt ${formatSigned(klumpp.targetVelEnuMps[2], 1)} m/s`,
        means:
          "Block II LGC Luminary tracks Eagle's 6-DOF state via IMU PIPAs and Rendezvous Radar through orbit insertion and docking with Columbia.",
        tone: "emerald",
      };
    }
    if (isAscent) {
      return {
        category: "GUIDANCE",
        title: "P11 / IGM TARGET vs ACTUAL STATE",
        badge: { label: `Δ ${formatDistance(horizErr)}`, tone: "cyan" },
        what: "Side-by-side East/North/Up position and velocity comparing Saturn V's live Earth-relative state against the ascent insertion target tracked by CMC P11 Monitor and IBM LVDC IGM.",
        howToRead:
          "CMD ACC (violet) shows the 3D steering acceleration; in AUTO, IBM LVDC commands the TVC gimbals while Block II CMC P11 independently monitors on its own IMU (and takes over in MANUAL).",
        now: `Horiz offset ${formatDistance(horizErr)} · Vz ${formatSigned(vehicle.velocityEnuMps[2], 1)} vs tgt ${formatSigned(klumpp.targetVelEnuMps[2], 1)} m/s`,
        means:
          "Block II CMC P11 tracks ascent state independently alongside IBM LVDC IGM through SECO-1 orbital insertion.",
        tone: "cyan",
      };
    }
    return {
      category: "GUIDANCE",
      title: "KLUMPP TARGET vs ACTUAL STATE",
      badge: { label: `Δ ${formatDistance(horizErr)}`, tone: "cyan" },
      what: "Side-by-side East/North/Up position and velocity comparing Eagle's current state against the active gate target and commanded acceleration (CMD ACC).",
      howToRead:
        "CMD ACC (violet) shows the 3D acceleration vector Klumpp needs; Eagle pitches its thrust bell to point along this vector.",
      now: `Horiz offset ${formatDistance(horizErr)} · Vz ${formatSigned(vehicle.velocityEnuMps[2], 1)} vs tgt ${formatSigned(klumpp.targetVelEnuMps[2], 1)} m/s`,
      means:
        "Klumpp updates CMD ACC every SERVICER cycle to close position and velocity errors simultaneously.",
      tone: "cyan",
    };
  }
  const lpd = safeFinite(klumpp.lpdAngleDeg, 0);
  return {
    category: "GUIDANCE",
    title: "LPD LOOK ANGLE & REDESIGNATION",
    badge: { label: `${lpd.toFixed(1)}°`, tone: "cyan" },
    what: "Angle down the Commander's triangular window glass where the AGC's targeted landing spot appears (0° = straight ahead, 45° = steep downward).",
    howToRead:
      "During P64 Approach, the crew sights along this exact degree mark on the window reticle to inspect boulders at the aim point.",
    now: `LPD ${lpd.toFixed(1)}° · Offset ${formatSigned(klumpp.redesignationOffsetEnuM[0], 1)}E, ${formatSigned(klumpp.redesignationOffsetEnuM[1], 1)}N m`,
    means:
      lpd >= 5 && lpd <= 42
        ? "Target landing site is inside the Commander's visible LPD window viewing cone."
        : "Target site is currently outside the nominal 5°–42° LPD window sightline.",
    tone: "cyan",
  };
}

export function buildSensorPopup(
  kind: "IMU_GIMBALS" | "PIPA" | "RADAR_STATUS" | "RADAR_SIGNAL",
  vehicle: VehicleState6Dof
): PopupContent {
  const { imu, radar } = vehicle;
  if (kind === "IMU_GIMBALS") {
    const midDeg = Math.abs(safeFinite(imu.gimbalAnglesRad[2], 0) * RAD_TO_DEG);
    const lock = imu.gimbalLockWarning || midDeg >= 70;
    return {
      category: "SENSOR",
      title: "IMU CDU GIMBAL ANGLES",
      badge: { label: lock ? "LOCK RISK" : "NOMINAL", tone: lock ? "crimson" : "cyan" },
      what: "Outer (X), Inner (Y), and Middle (Z) gimbal angles measured by Coupling Data Units on Apollo's 3-axis Inertial Measurement Unit.",
      howToRead:
        "Keep Middle Gimbal Z strictly below ±70° (turns crimson at ≥70°) to avoid mechanical gimbal lock.",
      now: `X ${formatRadAsDeg(imu.gimbalAnglesRad[0])} · Y ${formatRadAsDeg(imu.gimbalAnglesRad[1])} · Z ${formatRadAsDeg(imu.gimbalAnglesRad[2])}`,
      means: lock
        ? "WARNING: Middle gimbal is in the ≥70° gimbal-lock danger zone!"
        : "All three IMU gimbals are well clear of mechanical lock.",
      tone: lock ? "crimson" : "cyan",
    };
  }
  if (kind === "PIPA") {
    return {
      category: "SENSOR",
      title: "PIPA ACCELEROMETER PULSES",
      badge: { label: "INERTIAL ΔV", tone: "cyan" },
      what: "Cumulative quantized ΔV pulses counted by the three orthogonal Pulsed Integrating Pendulous Accelerometers inside the IMU.",
      howToRead:
        "Every thrust acceleration adds pulses; SERVICER reads these counters and combines them with computed lunar gravity to navigate.",
      now: `X ${Math.trunc(imu.pipaPulsesTotal[0])} · Y ${Math.trunc(imu.pipaPulsesTotal[1])} · Z ${Math.trunc(imu.pipaPulsesTotal[2])}`,
      means: "Continuously measuring non-gravitational thrust ΔV across all three inertial axes.",
      tone: "cyan",
    };
  }
  if (kind === "RADAR_STATUS") {
    const good = radar.dataGood;
    return {
      category: "SENSOR",
      title: "4-BEAM LANDING RADAR TELEMETRY",
      badge: { label: good ? "DATA GOOD" : "SEARCHING", tone: good ? "emerald" : "amber" },
      what: "Continuous-wave Doppler radar mounted on the descent stage providing direct lunar altitude (1 range beam) and 3-axis velocity (3 Doppler beams).",
      howToRead:
        "ANT POS 1 tilts aft for P63 braking; ANT POS 2 tilts down for upright P64–P66 landing. RNG + VEL LOCK assert DATA GOOD.",
      now: `POS ${radar.antennaPosition} · ALT ${radar.altitudeM !== null ? formatDistance(radar.altitudeM) : "UNLOCKED"} · RNG ${radar.slantRangeM !== null ? formatDistance(radar.slantRangeM) : "—"}`,
      means: good
        ? "Landing Radar is locked onto lunar terrain and actively correcting AGC inertial navigation drift."
        : "Waiting for altitude and antenna tilt to bring lunar surface echoes within radar lock limits.",
      tone: good ? "emerald" : "amber",
    };
  }
  const sig = Math.round(safeFinite(radar.signalStrength, 0) * 100);
  const tone: PopupTone = sig > 40 ? "emerald" : sig > 0 ? "amber" : "muted";
  return {
    category: "SENSOR",
    title: "LANDING RADAR RETURN SIGNAL",
    badge: { label: `${sig}%`, tone },
    what: "RF echo return strength reflected off the lunar regolith across the Landing Radar beams.",
    howToRead: "Strengthens as Eagle descends lower and pitches upright toward the surface.",
    now: `${sig}% RF RETURN`,
    means:
      sig > 40
        ? "Strong terrain return supporting reliable range and Doppler lock."
        : sig > 0
          ? "Weak grazing-angle return — intermittent or pending lock."
          : "No usable lunar echo yet (too high or off-angle).",
    tone,
  };
}

export function buildRadarBeamPopup(beam: LandingRadarBeam): PopupContent {
  const isRange = beam.kind === "range";
  const val = beam.locked
    ? isRange && beam.slantRangeM !== null
      ? formatDistance(beam.slantRangeM)
      : beam.dopplerVelMps !== null
        ? `${formatSigned(beam.dopplerVelMps, 1)} m/s`
        : "LOCKED"
    : "NO LOCK";
  return {
    category: "SENSOR",
    title: `LANDING RADAR BEAM ${beam.id} (${isRange ? "RANGE" : "DOPPLER VEL"})`,
    badge: { label: beam.locked ? "LOCKED" : "NO LOCK", tone: beam.locked ? "emerald" : "muted" },
    what: isRange
      ? "FM-CW slant-range beam measuring direct distance from Eagle's descent stage to the lunar surface."
      : "One of three angled CW Doppler beams whose frequency shifts combine into Eagle's 3-axis body velocity vector.",
    howToRead:
      "Emerald highlight indicates a valid lunar surface intersection within slant-range and incidence-angle limits.",
    now: `B${beam.id} = ${val}`,
    means: beam.locked
      ? `Beam ${beam.id} is actively intersecting the lunar surface and feeding valid ${isRange ? "range" : "Doppler velocity"} data.`
      : `Beam ${beam.id} is currently above max slant range or grazing off-angle.`,
    tone: beam.locked ? "emerald" : "muted",
  };
}

/* ============================================================================
 * Vehicle & 6-DOF Inspector Popups
 * ============================================================================ */

export function buildProfileTilePopup(
  tile: "ALT" | "VV" | "VH" | "SLANT" | "DOWN" | "CROSS" | "TD_SUMMARY",
  vehicle: VehicleState6Dof
): PopupContent {
  if (tile === "ALT") {
    return {
      category: "VEHICLE",
      title: "TRUE ALTITUDE AGL",
      badge: { label: formatDistance(vehicle.altitudeM), tone: "cyan" },
      what: "Exact 6-DOF physics altitude of Eagle's footpads above the sculpted lunar surface directly underneath.",
      howToRead: "Reaches 0.0 m at footpad contact (contact probes touch earlier at 1.7 m).",
      now: formatDistance(vehicle.altitudeM),
      means:
        vehicle.altitudeM <= 0.1
          ? "Footpads are on the lunar surface."
          : vehicle.altitudeM < 50
            ? "Final terminal descent just meters above Tranquility Base."
            : "Airborne in powered descent above lunar terrain.",
      tone: "cyan",
    };
  }
  if (tile === "VV") {
    const vv = vehicle.verticalSpeedMps;
    const tone: PopupTone = vv < -3 ? "amber" : vv < -0.1 ? "cyan" : "emerald";
    return {
      category: "VEHICLE",
      title: "VERTICAL VELOCITY",
      badge: { label: formatSpeed(vv, true), tone },
      what: "Up/down rate of climb or sink relative to local lunar vertical (negative = descending).",
      howToRead:
        "Touchdown structural limit is −3.0 m/s; nominal Apollo touchdown is around −0.5 to −1.2 m/s.",
      now: formatSpeed(vv, true),
      means:
        vv < -3
          ? "Descending faster than touchdown strut limit — safe while high, must slow before ground contact."
          : "Gentle vertical velocity safe for landing gear contact.",
      tone,
    };
  }
  if (tile === "VH") {
    const vh = vehicle.horizontalSpeedMps;
    return {
      category: "VEHICLE",
      title: "HORIZONTAL GROUND SPEED",
      badge: {
        label: formatSpeed(vh),
        tone: vh > 1.2 && vehicle.altitudeM < 20 ? "amber" : "cyan",
      },
      what: "Lateral speed skimming across the lunar surface (East/North magnitude).",
      howToRead:
        "Must be nulled below ~1.2 m/s before touchdown so footpads don't catch and tip the lander.",
      now: formatSpeed(vh),
      means:
        vh < 1.2
          ? "Horizontal drift cleanly nulled — safe for touchdown."
          : "Translating horizontally across the lunar surface toward the landing zone.",
      tone: "cyan",
    };
  }
  if (tile === "SLANT") {
    return {
      category: "VEHICLE",
      title: "SLANT RANGE TO TARGET",
      badge: { label: formatDistance(vehicle.slantRangeToTargetM), tone: "cyan" },
      what: "Straight-line 3D distance from Eagle to the Tranquility Base target beacon (combines altitude, downrange, and crossrange).",
      howToRead: "Shrinks monotonically toward 0 m as Eagle flies down the glide slope.",
      now: formatDistance(vehicle.slantRangeToTargetM),
      means: "3D straight-line separation between Eagle and Tranquility Base.",
      tone: "cyan",
    };
  }
  if (tile === "DOWN") {
    return {
      category: "VEHICLE",
      title: "DOWNRANGE DISTANCE",
      badge: { label: formatDistance(vehicle.downrangeToTargetM), tone: "cyan" },
      what: "Along-track East-West distance remaining from Eagle to Tranquility Base.",
      howToRead: "Starts ~480 km uprange at PDI and nulls to near 0 m at landing.",
      now: formatDistance(vehicle.downrangeToTargetM),
      means: "Remaining along-track ground distance to the landing site.",
      tone: "cyan",
    };
  }
  if (tile === "CROSS") {
    return {
      category: "VEHICLE",
      title: "CROSSRANGE OFFSET",
      badge: { label: formatDistance(vehicle.crossrangeToTargetM), tone: "cyan" },
      what: "North-South lateral offset perpendicular to the East-West approach ground track.",
      howToRead: "Kept near zero by Klumpp out-of-plane steering throughout descent.",
      now: formatDistance(vehicle.crossrangeToTargetM),
      means:
        Math.abs(vehicle.crossrangeToTargetM) < 30
          ? "Tightly aligned on the Tranquility Base approach centerline."
          : "Klumpp guidance is trimming lateral crossrange error.",
      tone: "cyan",
    };
  }
  const hasTd = vehicle.touchdownVerticalSpeedMps !== null;
  return {
    category: "VEHICLE",
    title: "RECORDED TOUCHDOWN METRICS",
    badge: { label: hasTd ? "RECORDED" : "PENDING", tone: hasTd ? "emerald" : "muted" },
    what: "Latched impact speeds (Vv vertical, Vh horizontal) and lander resting tilt recorded at first footpad touchdown.",
    howToRead: "Nominal limits: |Vv| ≤ 3.0 m/s, Vh ≤ 1.2 m/s, tilt ≤ 12°.",
    now: hasTd
      ? `Vv ${formatSpeed(vehicle.touchdownVerticalSpeedMps!, true)} · Vh ${formatSpeed(vehicle.touchdownHorizontalSpeedMps ?? 0)} · Tilt ${(vehicle.touchdownTiltDeg ?? 0).toFixed(1)}°`
      : "NOT YET LANDED",
    means: hasTd
      ? "Snapshot of exact spacecraft dynamics at the moment of lunar contact."
      : "Will latch automatically when Eagle's landing pads touch the Moon.",
    tone: hasTd ? "emerald" : "muted",
  };
}

export function buildMassPropPopup(
  kind: "DPS_PROP" | "RCS_PROP" | "MASS_CG" | "SLOSH",
  vehicle: VehicleState6Dof
): PopupContent {
  const { mass, propellant } = vehicle;
  if (kind === "DPS_PROP") {
    const pct = safeFinite(propellant.dpsPropellantPct, 0);
    const tone: PopupTone = propellant.lowLevelLight ? "crimson" : pct < 20 ? "amber" : "emerald";
    return {
      category: "VEHICLE",
      title: "DESCENT STAGE PROPELLANT",
      badge: { label: `${pct.toFixed(1)}%`, tone },
      what: "Hypergolic Aerozine-50 fuel + N₂O₄ oxidizer feeding the main Descent Propulsion System (8,200 kg full at PDI).",
      howToRead:
        "Hover time estimates seconds of 1-lunar-g hover remaining; low-level light trips below ~5–10%.",
      now: `${propellant.dpsPropellantTotalKg.toFixed(1)} kg (${pct.toFixed(1)}%) · Hover ~${safeFinite(propellant.hoverSecondsRemaining, 0).toFixed(0)} s`,
      means: propellant.lowLevelLight
        ? "LOW LEVEL caution active — minimal propellant remaining before depletion."
        : "Descent propellant feeding the DPS cleanly.",
      tone,
    };
  }
  if (kind === "RCS_PROP") {
    const pct =
      propellant.rcsPropellantInitialKg > 0
        ? (propellant.rcsPropellantKg / propellant.rcsPropellantInitialKg) * 100
        : 0;
    return {
      category: "VEHICLE",
      title: "RCS ATTITUDE PROPELLANT",
      badge: { label: `${pct.toFixed(0)}%`, tone: "cyan" },
      what: "Dedicated hypergolic propellant supply feeding the 16 Ascent Stage Reaction Control System attitude thrusters.",
      howToRead: "Depletes slowly in tiny pulses whenever the DAP corrects attitude.",
      now: `${propellant.rcsPropellantKg.toFixed(1)} kg (${pct.toFixed(1)}%)`,
      means: "Plentiful attitude control propellant remaining for all 4 RCS quads.",
      tone: "cyan",
    };
  }
  if (kind === "MASS_CG") {
    return {
      category: "VEHICLE",
      title: "MASS, CG & 3×3 INERTIA TENSOR",
      badge: { label: `${mass.totalMassKg.toFixed(0)} kg`, tone: "cyan" },
      what: "Component-summed rigid-body mass, Center of Gravity vector in LM Body coords, and full 3×3 moments & products of inertia (Ixx..Iyz).",
      howToRead:
        "As heavy descent fuel burns away, total mass drops by >50%, CG shifts upward toward the ascent cabin, and moments of inertia shrink.",
      now: `Mass ${mass.totalMassKg.toFixed(1)} kg · CG [${formatSigned(mass.cgBodyM[0], 3)}, ${formatSigned(mass.cgBodyM[1], 3)}, ${formatSigned(mass.cgBodyM[2], 3)}] m`,
      means: "Physics engine uses this exact live inertia tensor and CG shift every 40 Hz step.",
      tone: "cyan",
    };
  }
  const sx = safeFinite(propellant.sloshAngleRad[0], 0) * RAD_TO_DEG;
  const sy = safeFinite(propellant.sloshAngleRad[1], 0) * RAD_TO_DEG;
  const mag = Math.hypot(sx, sy);
  return {
    category: "VEHICLE",
    title: "2-AXIS PROPELLANT SLOSH PENDULUM",
    badge: { label: `${mag.toFixed(1)}°`, tone: mag > 8 ? "amber" : "cyan" },
    what: "Models liquid fuel sloshing back and forth inside the 4 spherical-cylindrical descent tanks as an equivalent damped spherical pendulum.",
    howToRead:
      "Orange dot deflects up to ±20° during rapid pitchovers or thruster bursts, imparting disturbance torque into the spacecraft.",
    now: `X ${formatSigned(sx, 1)}° · Y ${formatSigned(sy, 1)}°`,
    means:
      mag > 6
        ? "Noticeable propellant slosh wave active — DAP and baffles are damping the disturbance."
        : "Propellant tanks are calm with minimal slosh torque.",
    tone: mag > 8 ? "amber" : "cyan",
  };
}

export function buildPropulsionPopup(
  kind: "DPS_METRICS" | "TRIM_GIMBAL" | "RCS_JET",
  vehicle: VehicleState6Dof,
  jet?: RcsJetState
): PopupContent {
  const { dps } = vehicle;
  if (kind === "DPS_METRICS") {
    return {
      category: "VEHICLE",
      title: "DESCENT PROPULSION SYSTEM (DPS)",
      badge: {
        label: dps.ignited ? `${(dps.thrustN / 1000).toFixed(1)} kN` : "CUTOFF",
        tone: dps.ignited ? "amber" : "muted",
      },
      what: "TRW LMDE deep-throttling hypergolic rocket engine (max ~45.0 kN, vacuum Isp ~311 s) powering the entire lunar descent.",
      howToRead:
        "Check Thrust (kN), Mass Flow (kg/s), Chamber Temperature (K), and slow ±6° Trim Gimbal pitch/roll deflection.",
      now: `${(dps.thrustN / 1000).toFixed(2)} kN · ${dps.massFlowKgPerSec.toFixed(2)} kg/s · ${dps.chamberTempK.toFixed(0)} K`,
      means: dps.ignited
        ? "Main descent rocket engine is burning smoothly under AGC CH14 throttle control."
        : "Descent engine is shut down (cold chamber / zero propellant flow).",
      tone: dps.ignited ? "amber" : "muted",
    };
  }
  if (kind === "TRIM_GIMBAL") {
    const pDeg = safeFinite(dps.gimbalPitchRad, 0) * RAD_TO_DEG;
    const rDeg = safeFinite(dps.gimbalRollRad, 0) * RAD_TO_DEG;
    const pCmd = safeFinite(dps.gimbalPitchCmdRad, 0) * RAD_TO_DEG;
    const rCmd = safeFinite(dps.gimbalRollCmdRad, 0) * RAD_TO_DEG;
    return {
      category: "VEHICLE",
      title: "DPS SLOW TRIM GIMBAL (±6°)",
      badge: { label: `${formatSigned(pDeg, 2)}° / ${formatSigned(rDeg, 2)}°`, tone: "violet" },
      what: "Electric screw-jack actuators tilting the main engine bell up to ±6° at 0.2°/s so thrust stays pointed right through Eagle's shifting Center of Gravity.",
      howToRead:
        "Cyan square = AGC commanded gimbal angle (CH12); amber dot = physical nozzle position.",
      now: `ACT P ${formatSigned(pDeg, 2)}° R ${formatSigned(rDeg, 2)}° · CMD P ${formatSigned(pCmd, 2)}° R ${formatSigned(rCmd, 2)}°`,
      means:
        "Trimming engine alignment to eliminate parasitic pitch/roll torque and save RCS propellant.",
      tone: "violet",
    };
  }
  if (jet) {
    return {
      category: "VEHICLE",
      title: `RCS THRUSTER ${jet.id} (QUAD ${jet.quad})`,
      badge: { label: jet.firing ? "FIRING" : "IDLE", tone: jet.firing ? "amber" : "muted" },
      what: "One of 16 Ascent Stage 445 N (100 lbf) Reaction Control System thrusters arranged in four 4-jet quads around the LM hull.",
      howToRead:
        "Lights amber whenever AGC channels CH05/CH06 open its valve; bottom number tracks cumulative firing pulses.",
      now: `${jet.firing ? "VALVE OPEN" : "CLOSED"} · ${jet.thrustN.toFixed(0)} N · Duty ${(jet.dutyCycle * 100).toFixed(0)}% · ${jet.pulseCount} pulses`,
      means: jet.firing
        ? `Actively firing ${jet.thrustN.toFixed(0)} N pulse under DAP command.`
        : `Thruster idle (${jet.pulseCount} pulses fired so far this mission).`,
      tone: jet.firing ? "amber" : "muted",
    };
  }
  return {
    category: "VEHICLE",
    title: "16-JET RCS SYSTEM",
    badge: { label: "4 QUADS", tone: "cyan" },
    what: "Four thruster quads providing 3-axis rotational torque and fine attitude control.",
    howToRead: "Amber jets are actively firing.",
    now: "16 JETS READY",
    means: "Controlled directly by AGC channels CH05 and CH06.",
    tone: "cyan",
  };
}

export function buildLandingLegPopup(leg: LandingLegState): PopupContent {
  const strokeCm = safeFinite(leg.strutCompressionM, 0) * 100;
  const forceKn = safeFinite(leg.normalForceN, 0) / 1000;
  const tone: PopupTone = leg.footpadContact ? "emerald" : leg.probeContact ? "cyan" : "muted";
  return {
    category: "VEHICLE",
    title: `LANDING GEAR LEG ${leg.label}`,
    badge: { label: leg.footpadContact ? "PAD LOAD" : leg.probeContact ? "PROBE" : "CLEAR", tone },
    what: "Primary LM landing leg equipped with an aluminum-honeycomb crushable energy absorber (81 cm max stroke) and a 1.7 m surface contact probe.",
    howToRead:
      "PRB lights cyan on probe touch; PAD lights emerald on footpad load; bar shows honeycomb crush compression (amber → crimson >70%).",
    now: `CLR ${formatDistance(leg.groundClearanceM)} · STRK ${strokeCm.toFixed(1)} cm · ${forceKn.toFixed(1)} kN`,
    means: leg.footpadContact
      ? `Footpad bearing ${forceKn.toFixed(1)} kN of Eagle's lunar weight with ${strokeCm.toFixed(1)} cm honeycomb compression.`
      : leg.probeContact
        ? "1.7 m contact probe touching regolith — footpad about to make contact."
        : `Footpad is ${formatDistance(leg.groundClearanceM)} above local terrain.`,
    tone,
  };
}

export function buildEventLogPopup(count: number): PopupContent {
  return {
    category: "MISSION",
    title: "CHRONOLOGICAL MISSION EVENT LOG",
    badge: { label: `${count} EVENTS`, tone: "cyan" },
    what: "Timestamped audit trail of major milestones, staging, AGC phase shifts, radar locks, program alarms, touchdown, docking, and splashdown events.",
    howToRead: "Newest events appear at the top with MET timestamp and severity color coding.",
    now: `${count} event(s) logged`,
    means:
      count > 0
        ? "Scroll inside the log to review every recorded milestone and alarm since scenario start."
        : "Events will populate automatically as the mission progresses.",
    tone: "cyan",
  };
}

/* ============================================================================
 * Saturn V Launch Vehicle Inspector Popups
 * ============================================================================ */

export function buildSaturnStagingPopup(launch: LaunchVehicleTelemetry): PopupContent {
  const stageLabel =
    launch.activeStage === 1
      ? `S-IC (${launch.enginesActive}/5 F-1)`
      : launch.activeStage === 2
        ? `S-II (${launch.enginesActive}/5 J-2)`
        : launch.activeStage === 3
          ? `S-IVB (${launch.enginesActive}/1 J-2)`
          : "EARTH PARKING ORBIT (SECO-1)";
  const tone: PopupTone = launch.activeStage === 4 ? "emerald" : "amber";
  return {
    category: "VEHICLE",
    title: "SATURN V 3-STAGE STACK & SEPARATION STATUS",
    badge: { label: launch.stageName, tone },
    what: "Tracks the three-stage Saturn V SA-506 configuration from LC-39A hold-down release through S-IC/S-II/S-IVB staging, center engine cutoff (CECO), interstage skirt drop, and Launch Escape System (LES) jettison.",
    howToRead:
      "Amber highlights the currently burning stage; muted stages are already jettisoned; badges show live CECO, Interstage, LES, Hold-Down, and Tower Clear discretes.",
    now: `${stageLabel} · Prop ${launch.stagePropellantPct.toFixed(1)}% · ${launch.holdDownReleased ? "RELEASED" : "HOLD-DOWN"} · ${launch.towerCleared ? "TOWER CLEAR" : "ON PAD"}`,
    means:
      launch.activeStage === 4
        ? "All booster stages separated and S-IVB Burn 1 shut down cleanly in 185 km Earth parking orbit."
        : launch.centerEngineCutoff
          ? `${launch.stageName} inboard center engine shut down (CECO) to cap G-load & suppress pogo while outboard engines complete the burn.`
          : `${launch.stageName} burning nominally with ${launch.enginesActive} of ${launch.enginesTotal} engines active (${(launch.stagePropellantKg / 1000).toFixed(1)} t propellant remaining).`,
    tone,
  };
}

export function buildSaturnAeroPopup(
  kind: "MAX_Q" | "INCIDENCE" | "ASYM_TORQUE",
  launch: LaunchVehicleTelemetry
): PopupContent {
  const { aero } = launch;
  const qKpa = aero.dynamicPressurePa / 1000;
  const maxQKpa = aero.maxQPa / 1000;
  const windMps = Math.hypot(
    aero.windSpeedEnuMps[0],
    aero.windSpeedEnuMps[1],
    aero.windSpeedEnuMps[2]
  );

  if (kind === "MAX_Q") {
    const highQ = qKpa >= 25;
    const tone: PopupTone = highQ ? "amber" : qKpa < 0.05 ? "emerald" : "cyan";
    return {
      category: "VEHICLE",
      title: "MACH, DYNAMIC PRESSURE (q) & MAX-Q",
      badge: { label: highQ ? "MAX-Q ZONE" : `M ${aero.machNumber.toFixed(2)}`, tone },
      what: "Real-time aerodynamic Mach number, dynamic pressure q = ½ρv², peak encountered Max-Q, axial aerodynamic drag, and felt axial G-load.",
      howToRead:
        "Dynamic pressure turns amber above 25 kPa (Apollo 11 peaked near ~34 kPa at T+80 s, ~13 km altitude, Mach 1.7) before tapering smoothly to 0 kPa in vacuum.",
      now: `M ${aero.machNumber.toFixed(2)} · q ${qKpa.toFixed(2)} kPa (Peak ${maxQKpa.toFixed(2)} kPa) · Drag ${(aero.dragN / 1000).toFixed(1)} kN · ${launch.axialGLoad.toFixed(2)} G`,
      means: highQ
        ? "Peak aerodynamic loading regime (Max-Q) — vehicle structure and TVC gimbals are working hardest against transonic/supersonic air loads."
        : qKpa < 0.05
          ? "Above the sensible atmosphere — negligible aerodynamic pressure and drag."
          : "Ascending through Earth's US Standard Atmosphere with manageable aerodynamic pressure.",
      tone,
    };
  }

  if (kind === "INCIDENCE") {
    const totalInc = Math.hypot(aero.angleOfAttackDeg, aero.sideslipDeg);
    const tone: PopupTone = totalInc > 4 && qKpa > 10 ? "amber" : "cyan";
    return {
      category: "VEHICLE",
      title: "AERODYNAMIC INCIDENCE & JET-STREAM WIND",
      badge: { label: `α ${formatSigned(aero.angleOfAttackDeg, 1)}°`, tone },
      what: "Measures pitch Angle of Attack (α) and lateral Sideslip (β) relative to the air-relative velocity vector, plus ambient KSC wind shear speed.",
      howToRead:
        "During atmospheric flight, the LVDC gravity turn keeps α and β near 0° so aerodynamic bending moments (q·α) stay safely inside structural limits even through the ~12 km jet stream.",
      now: `α ${formatSigned(aero.angleOfAttackDeg, 2)}° · β ${formatSigned(aero.sideslipDeg, 2)}° · Wind ${windMps.toFixed(1)} m/s · Normal ${(aero.normalForceN / 1000).toFixed(1)} kN`,
      means:
        qKpa < 0.05
          ? "In vacuum — aerodynamic incidence produces zero bending load."
          : totalInc > 4
            ? "Elevated incidence angle in atmosphere — TVC gimbals actively steering back into the relative wind."
            : "Clean gravity-turn alignment keeping aerodynamic bending loads well within Saturn V margins.",
      tone,
    };
  }

  const txKnM = aero.aeroAsymmetryTorqueBodyNm[0] / 1000;
  const tyKnM = aero.aeroAsymmetryTorqueBodyNm[1] / 1000;
  const tzKnM = aero.aeroAsymmetryTorqueBodyNm[2] / 1000;
  const magKnM = Math.hypot(txKnM, tyKnM, tzKnM);
  const tone: PopupTone = magKnM > 250 ? "amber" : magKnM > 1 ? "cyan" : "muted";
  return {
    category: "VEHICLE",
    title: "AERODYNAMIC ASYMMETRY DISTURBANCE TORQUE",
    badge: { label: `${magKnM.toFixed(0)} kN·m`, tone },
    what: "3-axis body-frame disturbance torque [Tx, Ty, Tz] arising from realistic external cable tunnels, instrumentation fairings, and wind-shear normal force acting aft/forward of CG.",
    howToRead:
      "Peaks near Max-Q (~q × asymmetry lever arm) and vanishes in vacuum. Watch the TVC gimbals deflect slightly to trim out this real aerodynamic torque.",
    now: `[${formatSigned(txKnM, 1)}, ${formatSigned(tyKnM, 1)}, ${formatSigned(tzKnM, 1)}] kN·m (|T| ${magKnM.toFixed(1)} kN·m)`,
    means:
      magKnM < 1
        ? "Zero aerodynamic disturbance torque in vacuum — vehicle flying cleanly on inertial guidance."
        : `Aerodynamic fairing/wind asymmetry imparting ${magKnM.toFixed(1)} kN·m torque, actively trimmed out by the outboard engine TVC gimbals.`,
    tone,
  };
}

export function buildSaturnTvcPopup(
  kind: "METRICS" | "GIMBAL",
  launch: LaunchVehicleTelemetry
): PopupContent {
  const stageSpec =
    launch.activeStage <= 3 ? SATURN_V_STAGES[launch.activeStage - 1] : SATURN_V_STAGES[2];
  const maxGimbalDeg = stageSpec.gimbalMaxRad * RAD_TO_DEG;
  const pitchDeg = safeFinite(launch.gimbalPitchRad, 0) * RAD_TO_DEG;
  const yawDeg = safeFinite(launch.gimbalYawRad, 0) * RAD_TO_DEG;
  const thrustKn = launch.engineThrustN / 1000;
  const thrustText =
    thrustKn >= 1_000
      ? `${(thrustKn / 1000).toFixed(thrustKn >= 10_000 ? 1 : 2)} MN`
      : `${thrustKn.toFixed(1)} kN`;

  if (kind === "METRICS") {
    const active = thrustKn > 0.5;
    const isOrbit = launch.activeStage === 4;
    const isPadIdle = launch.activeStage === 1 && !launch.holdDownReleased;
    const badgeLabel = active ? thrustText : isOrbit ? "SECO-1" : isPadIdle ? "PAD IDLE" : "COAST";
    const tone: PopupTone = active ? "amber" : isOrbit ? "emerald" : "muted";
    const means = active
      ? `${launch.stageName} engines firing cleanly at ${launch.engineIspSec.toFixed(0)} s Isp.`
      : isOrbit
        ? "Main propulsion shut down cleanly after Earth Orbit Insertion (SECO-1)."
        : isPadIdle
          ? "Saturn V standing on KSC Launch Complex 39A hold-down arms prior to F-1 ignition."
          : "Stage engines cut off during interstage separation / ullage coast.";
    return {
      category: "VEHICLE",
      title: `${launch.stageName} PROPULSION & ENGINE METRICS`,
      badge: { label: badgeLabel, tone },
      what: "Live propulsion telemetry for the active Saturn V stage: combined thrust (MN/kN), altitude-compensated Specific Impulse (Isp), burning engine count, and stage propellant reserve.",
      howToRead:
        "F-1 engines climb from 33.85 MN (263 s Isp) at sea level to 38.7 MN (304 s Isp) near vacuum; J-2 cryogenic engines deliver 421 s vacuum Isp.",
      now: `${thrustText} · Isp ${launch.engineIspSec.toFixed(0)} s · ${launch.enginesActive}/${launch.enginesTotal} eng · Prop ${launch.stagePropellantPct.toFixed(1)}%`,
      means,
      tone,
    };
  }

  return {
    category: "VEHICLE",
    title: `HYDRAULIC TVC ENGINE GIMBAL (±${maxGimbalDeg.toFixed(1)}°)`,
    badge: { label: `${formatSigned(pitchDeg, 2)}° / ${formatSigned(yawDeg, 2)}°`, tone: "violet" },
    what: "Hydraulic Thrust Vector Control (TVC) actuators swiveling the outboard F-1 (±5.1°) or J-2 (±7.0°) engine bells to steer the pitch program and cancel wind-shear & asymmetry torques.",
    howToRead:
      "Crosshair plots instantaneous Pitch (vertical) and Yaw (horizontal) nozzle deflection normalized to the active stage's mechanical gimbal stop.",
    now: `PITCH ${formatSigned(pitchDeg, 2)}° · YAW ${formatSigned(yawDeg, 2)}°  (Limit ±${maxGimbalDeg.toFixed(1)}°)`,
    means:
      Math.hypot(pitchDeg, yawDeg) > 0.1
        ? "Outboard engine nozzles actively gimballing under IBM LVDC PRIMARY (AUTO) or Block II CMC BACKUP (MANUAL) closed-loop control."
        : "Engine nozzles centered along the Saturn V longitudinal thrust axis.",
    tone: "violet",
  };
}

export function buildSaturnMassPopup(
  vehicle: VehicleState6Dof,
  launch: LaunchVehicleTelemetry
): PopupContent {
  const { mass } = vehicle;
  const totalT = safeFinite(mass.totalMassKg, 0) / 1000;
  const dryT = safeFinite(mass.dryMassKg, 0) / 1000;
  return {
    category: "VEHICLE",
    title: "SATURN V STACK MASS, CG & INERTIA",
    badge: { label: `${totalT.toFixed(1)} t`, tone: "cyan" },
    what: "Live composite mass, Center of Gravity along the Saturn V body centerline (+Z measured upward from the S-IC engine gimbal plane), and 3×3 rigid-body inertia tensor of the active launch stack.",
    howToRead:
      "Total stack mass falls from ~2,948 t at LC-39A liftoff down to ~140 t in Earth parking orbit as S-IC RP-1/LOX, S-II LH₂/LOX, interstage, LES, and S-IVB Burn 1 propellant are expended.",
    now: `Stack ${totalT.toFixed(1)} t (Dry+Upper ${dryT.toFixed(1)} t) · CG [${formatSigned(mass.cgBodyM[0], 2)}, ${formatSigned(mass.cgBodyM[1], 2)}, ${formatSigned(mass.cgBodyM[2], 2)}] m`,
    means: `Active ${launch.stageName} configuration updates mass, CG lever arm, and moments of inertia every 40 Hz step for TVC gimbal authority and aerodynamic stability.`,
    tone: "cyan",
  };
}

/* ============================================================================
 * CSM-107 Columbia Cislunar Vehicle Inspector Popups
 * ============================================================================ */

export function buildCsmStackPopup(cislunar: CislunarTelemetry): PopupContent {
  const stackName =
    cislunar.stackConfig === "SIVB_STACK"
      ? "S-IVB + CSM-107 + LM-5"
      : cislunar.stackConfig === "CSM_FREE_TDE"
        ? "CSM-107 FREE (TD&E)"
        : "CSM-107 + LM-5 DOCKED";
  const tone: PopupTone = cislunar.losBehindMoon
    ? "crimson"
    : cislunar.dominantBody === "MOON"
      ? "emerald"
      : "cyan";
  return {
    category: "VEHICLE",
    title: "CSM-107 STACK CONFIGURATION & SOI",
    badge: { label: stackName, tone },
    what: "Tracks Apollo 11's cislunar structural configuration (S-IVB TLI stack → CSM free TD&E turnaround → hard-docked CSM+LM), active gravitational Sphere of Influence, SLA petal deployment, PTC roll, and far-side Earth LOS.",
    howToRead:
      "EARTH SOI switches to LUNAR SOI inside 66,183 km of the Moon. FAR-SIDE LOS turns crimson whenever the Moon occults Earth S-band communications.",
    now: `${stackName} · ${cislunar.dominantBody === "MOON" ? "LUNAR SOI" : "EARTH SOI"} · ${cislunar.lmDocked ? "LM DOCKED" : "LM UNDOCKED"}${cislunar.losBehindMoon ? " · FAR-SIDE LOS" : ""}`,
    means: cislunar.losBehindMoon
      ? "Behind the Moon's far side with Earth radio occulted — CMC Colossus executes LOI-1 autonomously."
      : cislunar.ptcRollActive
        ? "Docked CSM+LM stack executing Passive Thermal Control barbecue roll across translunar space."
        : `Stack configured as ${stackName} in ${cislunar.dominantBody === "MOON" ? "Lunar" : "Earth"} SOI.`,
    tone,
  };
}

export function buildCsmAstroPopup(cislunar: CislunarTelemetry): PopupContent {
  const inMoonSoi = cislunar.dominantBody === "MOON";
  const periluneText =
    cislunar.lunarPeriluneAltM !== null
      ? `Perilune ${formatDistance(cislunar.lunarPeriluneAltM)}`
      : "Perilune computing";
  return {
    category: "VEHICLE",
    title: "EARTH–MOON 3-BODY ASTRODYNAMICS",
    badge: { label: inMoonSoi ? "LUNAR SOI" : "EARTH SOI", tone: inMoonSoi ? "emerald" : "cyan" },
    what: "Simultaneous ranges, altitudes, and relative velocities to both Earth and the Moon in the Earth–Moon 3-body gravitational field, plus predicted lunar perilune altitude and ETA.",
    howToRead:
      "Earth distance climbs from ~6,556 km (185 km EPO) to ~384,400 km while Moon distance shrinks to ~1,850 km (115 km lunar perilune) for LOI-1.",
    now: `Earth ${formatDistance(cislunar.earthDistanceM)} (${formatSpeed(cislunar.earthSpeedMps)}) · Moon ${formatDistance(cislunar.moonDistanceM)} (${formatSpeed(cislunar.moonRelativeSpeedMps)}) · ${periluneText}`,
    means:
      cislunar.stackConfig === "CSM_FREE_TDE" && !cislunar.lmDocked
        ? `Executing TD&E docking approach at ${cislunar.dockingRangeM.toFixed(1)} m range (${cislunar.dockingClosureMps.toFixed(2)} m/s closure).`
        : `Navigating under simultaneous Earth + Moon gravity (${inMoonSoi ? "Moon-dominated" : "Earth-dominated"}).`,
    tone: inMoonSoi ? "emerald" : "cyan",
  };
}

export function buildCsmPropulsionPopup(
  kind: "METRICS" | "GIMBAL" | "PROPELLANT",
  vehicle: VehicleState6Dof,
  cislunar: CislunarTelemetry
): PopupContent {
  const isSivb = cislunar.stackConfig === "SIVB_STACK";
  const engineName = isSivb ? "S-IVB J-2 (TLI)" : "AJ10-137 SPS";
  const maxGimbalDeg =
    (isSivb ? SIVB_TLI_SPEC.gimbalMaxRad : CSM_SPEC.spsGimbalMaxRad) * RAD_TO_DEG;
  const pitchDeg = safeFinite(cislunar.gimbalPitchRad, 0) * RAD_TO_DEG;
  const yawDeg = safeFinite(cislunar.gimbalYawRad, 0) * RAD_TO_DEG;

  if (kind === "GIMBAL") {
    return {
      category: "VEHICLE",
      title: `${engineName} TVC GIMBAL (±${maxGimbalDeg.toFixed(1)}°)`,
      badge: {
        label: `${formatSigned(pitchDeg, 2)}° / ${formatSigned(yawDeg, 2)}°`,
        tone: "violet",
      },
      what: isSivb
        ? "S-IVB hydraulic TVC actuator swiveling the J-2 nozzle (±7.0°) under IBM LVDC PRIMARY (AUTO) or CMC BACKUP (MANUAL) to keep thrust aligned through the cislunar stack CG during TLI."
        : "Electromechanical 2-axis TVC actuators swiveling the Service Propulsion System nozzle (±4.5°) under Block II CMC Colossus primary command through the docked CSM+LM CG during MCC and LOI-1.",
      howToRead:
        "Crosshair plots instantaneous Pitch and Yaw deflection normalized to the active engine's gimbal limit.",
      now: `PITCH ${formatSigned(pitchDeg, 2)}° · YAW ${formatSigned(yawDeg, 2)}° (Limit ±${maxGimbalDeg.toFixed(1)}°)`,
      means: cislunar.engineIgnited
        ? isSivb
          ? "S-IVB J-2 gimbal actively steering TLI thrust under IBM LVDC (or CMC BACKUP in MANUAL)."
          : "SPS gimbal actively steering thrust through the composite CSM+LM CG under CMC Colossus."
        : "Main engine shut down — gimbals parked at trim reference.",
      tone: "violet",
    };
  }

  if (kind === "PROPELLANT") {
    return {
      category: "VEHICLE",
      title: "CISLUNAR PROPELLANT RESERVES",
      badge: { label: formatMass(vehicle.mass.totalMassKg), tone: "emerald" },
      what: "Tracks usable propellants across all three cislunar tanks: S-IVB LH₂/LOX (69.7 t TLI reserve), CSM SPS Aerozine-50/N₂O₄ (18.1 t for MCC/LOI/TEI), and SM RCS (600 kg across 4 quads).",
      howToRead:
        "S-IVB drains during TLI and is jettisoned after TD&E; SPS burns ~10.5 t during LOI-1 while reserving fuel for LOI-2 and Trans-Earth Injection (TEI).",
      now: `S-IVB ${formatMass(cislunar.s4bPropellantKg)} · SPS ${formatMass(cislunar.spsPropellantKg)} · SM RCS ${formatMass(cislunar.smRcsPropellantKg)}`,
      means: `Total composite stack mass ${formatMass(vehicle.mass.totalMassKg)} (dry ${formatMass(vehicle.mass.dryMassKg)}).`,
      tone: "emerald",
    };
  }

  const active = cislunar.engineIgnited && cislunar.engineThrustN > 50;
  return {
    category: "VEHICLE",
    title: `${engineName} VACUUM PROPULSION`,
    badge: {
      label: active ? formatThrust(cislunar.engineThrustN) : "COAST",
      tone: active ? "amber" : "muted",
    },
    what: isSivb
      ? "Single Rocketdyne J-2 cryogenic engine (1.023 MN, 421 s Isp) steered by the Saturn V IBM LVDC to impart ~3,159 m/s ΔV for Trans-Lunar Injection before SECO-2."
      : "Aerojet AJ10-137 hypergolic Service Propulsion System (91.2 kN, 314.5 s Isp) commanded by Block II CMC Colossus for Midcourse Corrections and the ~368 s far-side LOI-1 lunar capture burn.",
    howToRead:
      "Vgo counts down the velocity remaining in the current maneuver; burn duration tracks elapsed ignition time.",
    now: `${formatThrust(active ? cislunar.engineThrustN : 0)} · Isp ${cislunar.engineIspSec.toFixed(1)} s · Vgo ${Math.round(cislunar.vgoMps)} m/s`,
    means: active
      ? `${engineName} burning nominally with ${Math.round(cislunar.vgoMps)} m/s remaining.`
      : `${engineName} shut down — stack coasting in Earth–Moon 3-body space.`,
    tone: active ? "amber" : "muted",
  };
}

export function buildCsmRcsJetPopup(jet: RcsJetState, cmMode = false): PopupContent {
  const thrustN = safeFinite(jet.thrustN, cmMode ? 414 : 445);
  const dutyPct = Math.max(0, Math.min(100, safeFinite(jet.dutyCycle, 0) * 100));
  if (cmMode) {
    return {
      category: "VEHICLE",
      title: `CM-RCS THRUSTER ${jet.id} (CM-Q${jet.quad})`,
      badge: { label: jet.firing ? "FIRING" : "IDLE", tone: jet.firing ? "amber" : "muted" },
      what: "One of 12 CM-107 Command Module 414 N (93 lbf) Aerojet SE-8 hypergolic entry thrusters arranged in two redundant 6-jet aft rings for hypersonic lifting bank control and attitude damping.",
      howToRead:
        "Lights amber whenever CMC Colossus fires a bank-reversal or rate-damping pulse during atmospheric reentry; bottom number tracks cumulative pulses.",
      now: `${jet.firing ? "VALVE OPEN" : "CLOSED"} · ${thrustN.toFixed(0)} N · Duty ${dutyPct.toFixed(0)}% · ${jet.pulseCount} pulses`,
      means: jet.firing
        ? `Actively firing ${thrustN.toFixed(0)} N SE-8 CM-RCS pulse under CMC entry bank command.`
        : `Command Module SE-8 thruster idle (${jet.pulseCount} pulses fired so far).`,
      tone: jet.firing ? "amber" : "muted",
    };
  }
  return {
    category: "VEHICLE",
    title: `SM RCS THRUSTER ${jet.id} (QUAD ${jet.quad})`,
    badge: { label: jet.firing ? "FIRING" : "IDLE", tone: jet.firing ? "amber" : "muted" },
    what: "One of 16 CSM-107 Service Module 445 N (100 lbf) Marquardt R-4D Reaction Control System thrusters arranged in four external 4-jet quads.",
    howToRead:
      "Lights amber whenever CMC Colossus opens its valve for TD&E docking, PTC roll, or burn attitude trim; bottom number tracks cumulative pulses.",
    now: `${jet.firing ? "VALVE OPEN" : "CLOSED"} · ${thrustN.toFixed(0)} N · Duty ${dutyPct.toFixed(0)}% · ${jet.pulseCount} pulses`,
    means: jet.firing
      ? `Actively firing ${thrustN.toFixed(0)} N hypergolic pulse under CMC attitude command.`
      : `Service Module R-4D thruster idle (${jet.pulseCount} pulses fired so far).`,
    tone: jet.firing ? "amber" : "muted",
  };
}

/* ============================================================================
 * Continuous Mission Continuity, LM-5 Hardware & Propellant Tree Popups
 * ============================================================================ */

export function buildMissionContinuityOverviewPopup(
  mission: MissionContinuityTelemetry
): PopupContent {
  const tone: PopupTone = mission.continuousMission ? "emerald" : "cyan";
  return {
    category: "MISSION",
    title: "SEAMLESS CONTINUOUS MISSION",
    badge: {
      label: mission.continuousMission
        ? `FULL · ${mission.activeLeg}`
        : `CKPT · ${mission.activeLeg}`,
      tone,
    },
    what: "Tracks the single unbroken Apollo 11 flight state across all five mission legs (LAUNCH → CISLUNAR → DESCENT → ASCENT → RETURN) with zero background resets.",
    howToRead:
      "Every leg boundary uses an exact mathematical frame handoff (kscEnuToEci, moonInertialToTranquilityEnu, tranquilityEnuToMoonInertial, eciToPacificRecoveryEnu) preserving actual 6-DOF kinematics, GET, and propellant tanks.",
    now: `LEG ${mission.activeLeg} · GET ${formatGet(mission.missionElapsedSec)} · ${mission.handoffCount} exact handoff${mission.handoffCount === 1 ? "" : "s"}`,
    means: mission.continuousMission
      ? "Flying continuously across the full 195-hour Apollo 11 mission from Pad 39A to Tranquility Base, lunar orbit docking, TEI, reentry, and Pacific splashdown without resetting vehicle state."
      : "Started from an exploration/debug checkpoint and continuing seamlessly forward across subsequent mission legs.",
    tone,
  };
}

export function buildMissionGearPopup(mission: MissionContinuityTelemetry): PopupContent {
  const frac = Math.max(0, Math.min(1, safeFinite(mission.propellants.lmGearDeployFrac, 0)));
  const pct = Math.round(frac * 100);
  const deployed = frac >= 0.999;
  const deploying = frac > 0.001 && !deployed;
  const tone: PopupTone = deployed ? "emerald" : deploying ? "amber" : "muted";
  const badgeLabel = deployed ? "DEPLOYED 100%" : deploying ? `DEPLOYING ${pct}%` : "STOWED 0%";
  const means = deployed
    ? "All four LM-5 Eagle landing gear legs and 1.7 m contact probes are extended and downlocked for Powered Descent and touchdown."
    : deploying
      ? `Pyrotechnic uplock released after LM undocking — four landing legs unfolding (${pct}% deployed).`
      : "LM-5 Eagle's four landing gear legs remain folded inside the Saturn V SLA fairing (carried folded from T+0 through TLI, TD&E, Coast, and LOI).";
  return {
    category: "VEHICLE",
    title: "LM-5 EAGLE LANDING GEAR DEPLOYMENT",
    badge: { label: badgeLabel, tone },
    what: "Tracks the physical deployment fraction of LM-5 Eagle's four landing gear legs from folded stowage inside the Saturn V SLA at T+0 through full lunar-orbit extension.",
    howToRead:
      "0% STOWED IN SLA during launch & cislunar transfer → DEPLOYING % right after LM undocking in lunar orbit → 100% DEPLOYED & LOCKED before DOI and PDI.",
    now: `${badgeLabel} · ${mission.propellants.lmUndocked ? "LM UNDOCKED" : "IN STACK / DOCKED"}`,
    means,
    tone,
  };
}

export function buildMissionDockPopup(
  mission: MissionContinuityTelemetry,
  cislunar: CislunarTelemetry | null = null,
  ascent: AscentRendezvousTelemetry | null = null,
  reentry: ReentryTelemetry | null = null
): PopupContent {
  if (mission.activeLeg === "RETURN" || reentry) {
    const lmJett = Boolean(reentry?.lmJettisoned ?? true);
    return {
      category: "VEHICLE",
      title: "LM-5 / CSM-107 DOCKING STATE",
      badge: {
        label: lmJett ? "LM JETTISONED" : "DOCKED PRE-TEI",
        tone: lmJett ? "cyan" : "emerald",
      },
      what: "Tracks the structural mating state of LM-5 Eagle across the continuous 5-leg mission: SLA stowage → TD&E extraction → docked transfer → lunar orbit undocking → lunar orbit hard dock → pre-TEI jettison.",
      howToRead:
        "Once Armstrong, Aldrin, and lunar samples transfer back into Columbia, Eagle's Ascent Stage is undocked and left in lunar orbit prior to far-side TEI.",
      now: `${lmJett ? "LM JETTISONED" : "DOCKED PRE-TEI"} · LEG ${mission.activeLeg}`,
      means: lmJett
        ? "LM-5 Eagle Ascent Stage has been jettisoned in lunar orbit — Columbia flies solo for TEI, Transearth Coast, and Earth reentry."
        : "Crew and lunar samples transferring into Columbia ahead of pre-TEI LM jettison.",
      tone: lmJett ? "cyan" : "emerald",
    };
  }
  if (ascent?.docked) {
    return {
      category: "VEHICLE",
      title: "LM-5 / CSM-107 DOCKING STATE",
      badge: { label: "HARD DOCKED", tone: "emerald" },
      what: "Tracks the structural mating state of LM-5 Eagle across the continuous mission: SLA stowage → TD&E extraction → docked transfer → lunar orbit undocking → lunar orbit rendezvous hard dock.",
      howToRead:
        "HARD DOCKED confirms Eagle's Ascent Stage docking drogue has latched onto CSM-107 Columbia's probe in 110 km lunar orbit.",
      now: `HARD DOCKED · LEG ${mission.activeLeg}`,
      means:
        "LM-5 Eagle Ascent Stage and CSM-107 Columbia are hard-docked in lunar orbit ready for crew and lunar sample transfer.",
      tone: "emerald",
    };
  }
  const undocked =
    mission.propellants.lmUndocked ||
    mission.activeLeg === "DESCENT" ||
    mission.activeLeg === "ASCENT";
  const stowed =
    !undocked &&
    (mission.activeLeg === "LAUNCH" ||
      (cislunar !== null && !cislunar.lmDocked && cislunar.stackConfig === "SIVB_STACK"));
  const extracting =
    !undocked &&
    !stowed &&
    cislunar !== null &&
    !cislunar.lmDocked &&
    cislunar.stackConfig === "CSM_FREE_TDE";
  const tone: PopupTone =
    mission.activeLeg === "ASCENT"
      ? "amber"
      : undocked
        ? "emerald"
        : extracting
          ? "amber"
          : stowed
            ? "muted"
            : "cyan";
  const label =
    mission.activeLeg === "ASCENT"
      ? "RENDEZVOUS"
      : undocked
        ? "UNDOCKED"
        : stowed
          ? "STOWED IN SLA"
          : extracting
            ? "TD&E EXTRACTION"
            : "DOCKED";
  const means =
    mission.activeLeg === "ASCENT"
      ? "LM-5 Eagle Ascent Stage is flying solo from Tranquility Base through Coelliptic Rendezvous to re-dock with CSM-107 Columbia."
      : undocked
        ? "LM-5 Eagle has separated from CSM-107 Columbia in 110 km lunar orbit to execute DOI and Powered Descent while Columbia remains overhead."
        : stowed
          ? "LM-5 Eagle rides folded inside the Spacecraft-LM Adapter (SLA) atop the S-IVB third stage."
          : extracting
            ? "CSM-107 Columbia has turned 180° to dock with and extract LM-5 Eagle from the open SLA petals."
            : "CSM-107 Columbia and LM-5 Eagle are hard-docked nose-to-nose through cislunar coast and LOI-1.";
  return {
    category: "VEHICLE",
    title: "LM-5 / CSM-107 DOCKING STATE",
    badge: { label, tone },
    what: "Tracks the structural mating state of LM-5 Eagle across the continuous mission: SLA stowage → TD&E extraction → docked transfer → lunar orbit undocking → lunar orbit rendezvous hard dock.",
    howToRead:
      "STOWED IN SLA during Launch & TLI → DOCKED after TD&E through LOI-1 → UNDOCKED prior to DOI/Descent → RENDEZVOUS / HARD DOCKED during Lunar Ascent.",
    now: `${label} · LEG ${mission.activeLeg}`,
    means,
    tone,
  };
}

export function buildMissionStagingPopup(
  mission: MissionContinuityTelemetry,
  ascent: AscentRendezvousTelemetry | null = null
): PopupContent {
  const staged = Boolean(mission.propellants.lmStaged || ascent?.staged);
  return {
    category: "VEHICLE",
    title: "LM-5 PYROTECHNIC STAGING STATE",
    badge: { label: staged ? "STAGED" : "MATED", tone: staged ? "amber" : "muted" },
    what: "Tracks the four pyrotechnic interstage bolts and guillotine umbilical cutter separating LM-5 Eagle's Ascent Stage from the Descent Stage.",
    howToRead:
      "MATED through launch, cislunar transfer, landing, and Tranquility Base surface stay; flips to STAGED at lunar liftoff when the Descent Stage remains permanently on the Moon as a launch pad.",
    now: staged ? "STAGED · DESCENT STAGE LEFT BEHIND" : "MATED (ASCENT + DESCENT)",
    means: staged
      ? "Pyrotechnic bolts fired cleanly — the 2,034 kg Descent Stage remains at Statio Tranquillitatis while the Ascent Stage flies solo to Columbia."
      : "Ascent and Descent Stages remain structurally mated.",
    tone: staged ? "amber" : "muted",
  };
}

export function buildMissionSmJettisonPopup(
  mission: MissionContinuityTelemetry,
  reentry: ReentryTelemetry | null = null
): PopupContent {
  const jettisoned = Boolean(
    mission.propellants.smJettisoned || mission.smJettisoned || reentry?.smJettisoned
  );
  return {
    category: "VEHICLE",
    title: "SERVICE MODULE JETTISON STATE",
    badge: {
      label: jettisoned ? "SM JETTISONED" : "SM ATTACHED",
      tone: jettisoned ? "amber" : "cyan",
    },
    what: "Tracks the pyrotechnic separation of the cylindrical Service Module (SPS engine, fuel cells, O₂/H₂ tanks, SM-RCS) from CM-107 Columbia about 14 minutes before Earth Entry Interface.",
    howToRead:
      "ATTACHED through launch, cislunar transfer, lunar orbit, far-side TEI, and Transearth Coast; flips to SM JETTISONED at P62 CM/SM separation exposing the blunt AVCOAT heat shield.",
    now: jettisoned ? "SM JETTISONED · CM-107 SOLO" : "SM ATTACHED (CSM-107 STACK)",
    means: jettisoned
      ? "Service Module separated cleanly — CM-107 Columbia enters Earth's atmosphere blunt AVCOAT heat-shield forward on 12-jet CM-RCS."
      : "Service Module remains mated supplying AJ10-137 SPS thrust, power, and 16-jet SM-RCS.",
    tone: jettisoned ? "amber" : "cyan",
  };
}

export function buildMissionHandoffPopup(mission: MissionContinuityTelemetry): PopupContent {
  const count = mission.handoffCount;
  const tone: PopupTone = count > 0 ? "cyan" : "muted";
  return {
    category: "MISSION",
    title: "EXACT COORDINATE FRAME HANDOFFS",
    badge: { label: `${count} EXACT`, tone },
    what: "Counts exact mathematical reference-frame transforms completed during this run (KSC ENU → Earth Inertial ECI, Moon Inertial → Tranquility ENU, Tranquility ENU → Moon Inertial, and Earth Inertial → Pacific Recovery ENU).",
    howToRead:
      "These are pure mathematical coordinate conversions — NOT checkpoint resets. Position, velocity, attitude, GET, and remaining fuel transfer bit-for-bit.",
    now: `${count} frame transform${count === 1 ? "" : "s"} completed · Active leg: ${mission.activeLeg}`,
    means:
      count === 0
        ? "Still in the initial coordinate frame — no frame handoffs executed yet."
        : count === 1
          ? "Completed 1 exact mathematical frame handoff with zero state or propellant reset."
          : `Completed ${count} exact mathematical frame handoffs across the 5-leg Apollo 11 mission with zero state resets.`,
    tone,
  };
}

export function buildMissionManeuverWindowsPopup(
  mission: MissionContinuityTelemetry
): PopupContent {
  const parts: string[] = [];
  if (mission.tliWindowSec !== null) {
    parts.push(`TLI GET ${formatGet(mission.tliWindowSec)}`);
  }
  if (mission.mcc2DeltaVMps !== null) {
    parts.push(`MCC-2 ${safeFinite(mission.mcc2DeltaVMps, 0).toFixed(2)} m/s`);
  }
  if (mission.doiWindowSec !== null) {
    parts.push(`DOI GET ${formatGet(mission.doiWindowSec)}`);
  }
  if (mission.ascentWindowSec !== null && mission.ascentWindowSec !== undefined) {
    parts.push(`ASCENT GET ${formatGet(mission.ascentWindowSec)}`);
  }
  if (mission.teiWindowSec !== null && mission.teiWindowSec !== undefined) {
    parts.push(`TEI GET ${formatGet(mission.teiWindowSec)}`);
  }
  if (mission.mccReturnDeltaVMps !== null && mission.mccReturnDeltaVMps !== undefined) {
    parts.push(`MCC-5 ${safeFinite(mission.mccReturnDeltaVMps, 0).toFixed(2)} m/s`);
  }
  return {
    category: "GUIDANCE",
    title: "DYNAMICALLY SOLVED MANEUVER WINDOWS",
    badge: { label: `${parts.length} SOLVED`, tone: parts.length > 0 ? "cyan" : "muted" },
    what: "Displays live burn windows and midcourse trim magnitudes solved directly from the spacecraft's actual continuous 6-DOF orbital state — never hardcoded checkpoint values.",
    howToRead:
      "TLI Window targets Moon ephemeris; MCC-2 trims lunar perilune; DOI times descent orbit; Ascent Window times liftoff to Columbia; TEI Window times far-side lunar escape; MCC-5 locks the -6.48° Earth Entry Interface corridor.",
    now: parts.length > 0 ? parts.join(" · ") : "NO ACTIVE MANEUVER WINDOW",
    means:
      parts.length > 0
        ? "Autonomous mission guidance solved these maneuver parameters from your exact live trajectory."
        : "Maneuver windows appear once the spacecraft enters Earth Parking Orbit, Translunar Coast, Lunar Orbit, Surface Stay, or Transearth Coast.",
    tone: parts.length > 0 ? "cyan" : "muted",
  };
}

/* ============================================================================
 * Stage 4: LM-5 Ascent Stage & Rendezvous Radar Popups
 * ============================================================================ */

export function buildAscentStagingApsPopup(
  kind: "STAGING" | "APS_PROP" | "RCS_PROP" | "METRICS",
  vehicle: VehicleState6Dof,
  ascent: AscentRendezvousTelemetry
): PopupContent {
  if (kind === "STAGING") {
    return {
      category: "VEHICLE",
      title: "PYROTECHNIC STAGING & RS-18 APS",
      badge: {
        label: ascent.staged ? "STAGED" : "MATED ON PAD",
        tone: ascent.staged ? "amber" : "emerald",
      },
      what: "Separates LM-5 Eagle's 4,679 kg Ascent Stage from the 2,034 kg Descent Stage via 4 explosive bolts and an umbilical guillotine milliseconds before RS-18 APS ignition.",
      howToRead:
        "MATED ON PAD before liftoff; STAGED · DESCENT LEFT BEHIND permanently once pyrotechnic separation fires at Statio Tranquillitatis.",
      now: `${ascent.staged ? "STAGED · DESCENT LEFT BEHIND" : "MATED ON PAD"} · ${ascent.apsIgnited ? `APS BURN (${formatThrust(ascent.apsThrustN)})` : "APS OFF"}`,
      means: ascent.staged
        ? "Ascent Stage flying solo — the Descent Stage remains permanently on Tranquility Base as Apollo 11's lunar launch pad."
        : "Eagle rests intact on Tranquility Base awaiting lunar liftoff window.",
      tone: ascent.staged ? "amber" : "emerald",
    };
  }
  if (kind === "APS_PROP") {
    const pct = Math.max(0, Math.min(100, safeFinite(ascent.apsPropellantPct, 0)));
    const tone: PopupTone = pct < 5 ? "crimson" : pct < 15 ? "amber" : "emerald";
    return {
      category: "VEHICLE",
      title: "RS-18 APS PROPELLANT (AEROZINE-50 / NTO)",
      badge: { label: `${pct.toFixed(1)}%`, tone },
      what: "Hypergolic Aerozine-50 / N₂O₄ propellant loaded in Eagle's Ascent Stage spherical tanks feeding the fixed 15.57 kN (3,500 lbf), 311 s Isp RS-18 Lunar Module Ascent Engine.",
      howToRead:
        "Drains at ~5.105 kg/s throughout the ~434 s P12 powered ascent burn to reach ~16.7 × 87 km lunar orbit.",
      now: `${formatMass(ascent.apsPropellantKg)} / ${formatMass(ascent.apsPropellantInitialKg)} (${pct.toFixed(1)}%)`,
      means: ascent.apsIgnited
        ? `Burning at full fixed thrust (${formatThrust(ascent.apsThrustN)}) with ${formatMass(ascent.apsPropellantKg)} remaining.`
        : `${formatMass(ascent.apsPropellantKg)} of RS-18 APS propellant remaining in Ascent Stage tanks.`,
      tone,
    };
  }
  if (kind === "RCS_PROP") {
    const rcsKg = Math.max(0, safeFinite(vehicle.propellant.rcsPropellantKg, 0));
    const rcsInitKg = Math.max(0, safeFinite(vehicle.propellant.rcsPropellantInitialKg, 0));
    const rcsPct = rcsInitKg > 0 ? Math.max(0, Math.min(100, (rcsKg / rcsInitKg) * 100)) : 0;
    return {
      category: "VEHICLE",
      title: "LM ASCENT 16-JET RCS PROPELLANT",
      badge: { label: `${rcsPct.toFixed(1)}%`, tone: "cyan" },
      what: "Hypergolic propellant feeding the 16 Marquardt R-4D (445 N) attitude and translation thrusters across four Ascent Stage quads.",
      howToRead:
        "During P12 ascent, RCS compensates for the non-gimbaled APS CG offset; in lunar orbit, RCS makes the CSI, CDH and TPI burns under P41, and the crew's braking and docking.",
      now: `${formatMass(rcsKg)} (${rcsPct.toFixed(1)}%)`,
      means: `Ascent Stage RCS holds ${formatMass(rcsKg)} across Systems A and B.`,
      tone: "cyan",
    };
  }
  return {
    category: "VEHICLE",
    title: "RS-18 LMAE FIXED PROPULSION & MASS",
    badge: {
      label: ascent.apsIgnited ? formatThrust(ascent.apsThrustN) : "OFF",
      tone: ascent.apsIgnited ? "amber" : "muted",
    },
    what: "Rocketdyne / Bell RS-18 Ascent Engine parameters: fixed 15.57 kN vacuum thrust (non-throttleable, non-gimbaled), 311 s Isp, VGO, burn TGO, and live Ascent Stage mass.",
    howToRead:
      "Because the RS-18 engine has no throttle and no gimbal, LGC P12 steers solely via the 16-jet RCS and cuts off cleanly when target insertion velocity is met.",
    now: `${formatThrust(ascent.apsIgnited ? ascent.apsThrustN : 0)} · Isp ${safeFinite(ascent.apsIspSec, 311).toFixed(1)} s · Vgo ${safeFinite(ascent.velocityToGoMps, 0).toFixed(1)} m/s · Mass ${formatMass(vehicle.mass.totalMassKg)}`,
    means: ascent.apsIgnited
      ? `RS-18 APS burning nominally (${safeFinite(ascent.timeToCutoffSec, 0).toFixed(1)} s TGO).`
      : `RS-18 APS shut down; Ascent Stage mass ${formatMass(vehicle.mass.totalMassKg)} (dry ${formatMass(vehicle.mass.dryMassKg)}).`,
    tone: ascent.apsIgnited ? "amber" : "muted",
  };
}

export function buildAscentRadarTrackPopup(
  kind: "RADAR_TRACK" | "LUNAR_ORBIT",
  ascent: AscentRendezvousTelemetry
): PopupContent {
  if (kind === "LUNAR_ORBIT") {
    const tone: PopupTone = ascent.docked ? "emerald" : "cyan";
    const hasNext =
      ascent.nextManeuverEtaSec !== null &&
      ascent.nextManeuverDvMps !== null &&
      Number.isFinite(ascent.nextManeuverEtaSec) &&
      Number.isFinite(ascent.nextManeuverDvMps);
    return {
      category: "GUIDANCE",
      title: "SELENOCENTRIC ORBIT & COELLIPTIC MANEUVER",
      badge: { label: ascent.activeManeuver, tone },
      what: "LM-5 Eagle's osculating perilune × apolune lunar orbit alongside active and upcoming coelliptic rendezvous burns (P12 → CSI → CDH → TPI → TPF → Docking).",
      howToRead:
        "P12 inserts into ~16.7 × 87 km; CSI & CDH establish a coelliptic orbit some 28 km below Columbia; TPI & TPF raise Eagle to match Columbia's ~110 km orbit.",
      now: `Pe ${formatDistance(ascent.lunarOrbitPeriluneAltM)} × Ap ${formatDistance(ascent.lunarOrbitApoluneAltM)} (e = ${safeFinite(ascent.lunarOrbitEccentricity, 0).toFixed(4)})`,
      means: hasNext
        ? `Next maneuver scheduled in ${Math.round(safeFinite(ascent.nextManeuverEtaSec!, 0))} s (planned ΔV ${safeFinite(ascent.nextManeuverDvMps!, 0).toFixed(1)} m/s).`
        : ascent.docked
          ? "Hard-docked to CSM-107 Columbia in circular lunar orbit."
          : `Executing active maneuver: ${ascent.activeManeuver}.`,
      tone,
    };
  }
  const safeElevDeg = safeFinite(ascent.csmElevationDeg, 0);
  const safePhaseDeg = safeFinite(ascent.csmPhaseAngleDeg, 0);
  const nearTpi = Math.abs(safeElevDeg - 26.6) <= 4.0;
  const tone: PopupTone = ascent.docked
    ? "emerald"
    : nearTpi
      ? "amber"
      : ascent.radarLocked
        ? "emerald"
        : "muted";
  return {
    category: "SENSOR",
    title: "RENDEZVOUS RADAR & CSM-107 COLUMBIA TRACK",
    badge: {
      label: ascent.docked ? "HARD DOCK" : ascent.radarLocked ? "RR LOCK" : "SEARCH",
      tone,
    },
    what: "Live transponder tracking of CSM-107 Columbia from LM-5 Eagle's Rendezvous Radar: slant range, range rate, LOS elevation angle (26.6° TPI trigger), orbital phase ahead, and Δh coelliptic altitude separation.",
    howToRead:
      "In the lower coelliptic orbit, Eagle catches up to Columbia from behind and below. When Columbia rises to 26.6° elevation above local horizontal, the LGC's P34 aims the TPI intercept burn.",
    now: `RNG ${formatDistance(ascent.csmRangeM)} · RATE ${formatSpeed(ascent.csmRangeRateMps, true)} · EL ${safeElevDeg.toFixed(1)}° · Δh ${formatDistance(ascent.deltaAltitudeM)}`,
    means: ascent.docked
      ? "Docked with CSM-107 Columbia. The range is from one ship's centre of mass to the other's."
      : nearTpi
        ? `Columbia is near the classic 26.6° TPI elevation window (${safeElevDeg.toFixed(1)}°) — Terminal Phase Initiation corridor!`
        : ascent.radarLocked
          ? `Rendezvous Radar locked onto Columbia at ${formatDistance(ascent.csmRangeM)} (${safePhaseDeg.toFixed(1)}° phase).`
          : "Searching for CSM-107 Columbia transponder lock.",
    tone,
  };
}

/* ============================================================================
 * Stage 5: CM-107 Return, AVCOAT Reentry & Earth Landing System Popups
 * ============================================================================ */

export function buildReentryStackPopup(
  kind: "STACK" | "SPS_PROP" | "CMRCS_PROP" | "METRICS",
  vehicle: VehicleState6Dof,
  reentry: ReentryTelemetry
): PopupContent {
  if (kind === "STACK") {
    const tone: PopupTone = reentry.smJettisoned ? "amber" : reentry.spsIgnited ? "amber" : "cyan";
    return {
      category: "VEHICLE",
      title: "RETURN STACK & TEI PROPULSION",
      badge: { label: reentry.smJettisoned ? "CM-107 SOLO" : "CSM-107", tone },
      what: "Tracks Apollo 11's return stack configuration from lunar orbit LM-5 Ascent Stage jettison and far-side AJ10-137 SPS Trans-Earth Injection through Service Module separation about 14 minutes before Entry Interface.",
      howToRead:
        "LM JETTISONED confirms Eagle was released in lunar orbit; SM JETTISONED confirms the Service Module separated so CM-107 enters blunt AVCOAT heat-shield forward.",
      now: `${reentry.lmJettisoned ? "LM JETT" : "LM MATED"} · ${reentry.smJettisoned ? "SM JETT (CM-107 SOLO)" : "SM ATTACHED"} · ${reentry.spsIgnited ? `SPS ${formatThrust(reentry.spsThrustN)}` : "SPS OFF"}`,
      means: reentry.smJettisoned
        ? "CM-107 Columbia flying solo at ~5,550 kg entry mass with 12-jet CM-RCS active."
        : reentry.spsIgnited
          ? `AJ10-137 SPS firing at ${formatThrust(reentry.spsThrustN)} (${safeFinite(reentry.teiVgoMps, 0).toFixed(1)} m/s Vgo remaining).`
          : "CSM-107 Columbia intact and coasting along the Earth-return trajectory.",
      tone,
    };
  }
  if (kind === "SPS_PROP") {
    const pct =
      CSM_SPEC.spsPropellantLoadedKg > 0
        ? Math.max(
            0,
            Math.min(
              100,
              (safeFinite(reentry.spsPropellantKg, 0) / CSM_SPEC.spsPropellantLoadedKg) * 100
            )
          )
        : 0;
    return {
      category: "VEHICLE",
      title: "AJ10-137 SPS PROPELLANT",
      badge: {
        label: reentry.smJettisoned ? "JETTISONED" : `${pct.toFixed(1)}%`,
        tone: reentry.smJettisoned ? "muted" : "cyan",
      },
      what: "Remaining Aerozine-50/N₂O₄ propellant in the Service Module powering far-side Trans-Earth Injection (TEI, ~990 m/s) and MCC-5 return midcourse trims.",
      howToRead: "Drops to 0 kg once the Service Module is jettisoned prior to Entry Interface.",
      now: `${formatMass(reentry.spsPropellantKg)} (${pct.toFixed(1)}%)`,
      means: reentry.smJettisoned
        ? "Service Module and remaining SPS tankage have been jettisoned prior to atmospheric entry."
        : `${formatMass(reentry.spsPropellantKg)} of SPS propellant remaining for TEI and MCC-5.`,
      tone: reentry.smJettisoned ? "muted" : "cyan",
    };
  }
  if (kind === "CMRCS_PROP") {
    const initKg = Math.max(1, safeFinite(reentry.cmRcsPropellantInitialKg, 110));
    const kg = Math.max(0, safeFinite(reentry.cmRcsPropellantKg, 0));
    const pct = Math.max(0, Math.min(100, (kg / initKg) * 100));
    return {
      category: "VEHICLE",
      title: "12-JET CM-RCS ENTRY PROPELLANT",
      badge: { label: `${pct.toFixed(1)}%`, tone: "emerald" },
      what: "Dedicated hypergolic propellant inside CM-107's aft compartment feeding two redundant 6-jet Aerojet SE-8 thruster rings (414 N each, 290 s Isp).",
      howToRead:
        "Reserved exclusively for post-SM-jettison blunt-body alignment, hypersonic lifting bank reversals, and attitude rate damping before drogue deploy.",
      now: `${formatMass(kg)} / ${formatMass(initKg)} (${pct.toFixed(1)}%)`,
      means: `12-jet CM-RCS holds ${formatMass(kg)} across Rings A and B.`,
      tone: "emerald",
    };
  }
  return {
    category: "VEHICLE",
    title: "RETURN PROPULSION & MASS METRICS",
    badge: { label: formatMass(vehicle.mass.totalMassKg), tone: "cyan" },
    what: "Live AJ10-137 SPS thrust, TEI VGO / burn TGO, Earth distance, inertial flight-path angle γ, and live spacecraft total vs dry mass.",
    howToRead:
      "Notice spacecraft mass drop sharply at Service Module jettison down to CM-107's ~5,550 kg entry mass.",
    now: `Earth ${formatDistance(reentry.earthDistanceM)} · γ ${safeFinite(reentry.flightPathAngleDeg, 0).toFixed(2)}° · Mass ${formatMass(vehicle.mass.totalMassKg)}`,
    means: `Total vehicle mass ${formatMass(vehicle.mass.totalMassKg)} (dry ${formatMass(vehicle.mass.dryMassKg)}).`,
    tone: "cyan",
  };
}

export function buildReentryThermalPopup(reentry: ReentryTelemetry): PopupContent {
  const tempK = Math.round(safeFinite(reentry.heatShieldTempK, 300));
  const flux = safeFinite(reentry.heatFluxWcm2, 0);
  const load = Math.round(safeFinite(reentry.heatLoadJcm2, 0));
  const ablated = safeFinite(reentry.avcoatAblatedKg, 0);
  const gLoad = safeFinite(reentry.gLoad, 0);
  const peakG = safeFinite(reentry.peakGLoad, 0);
  const tone: PopupTone = reentry.commBlackout
    ? "crimson"
    : tempK > 900 || gLoad > 2
      ? "amber"
      : "emerald";
  return {
    category: "VEHICLE",
    title: "AVCOAT HEAT SHIELD & HYPERSONIC ENTRY",
    badge: {
      label: reentry.commBlackout ? "COMM BLACKOUT" : `${tempK} K`,
      tone,
    },
    what: "Tracks Sutton-Graves convective + radiative stagnation heating across CM-107's 3.91 m AVCOAT 5026-39 ablative heat shield, S-band plasma ionization blackout (>15 W/cm²), sensed G-load, Mach number, dynamic pressure, and offset-CG lifting bank control (L/D ≈ 0.30).",
    howToRead:
      "AVCOAT chars and ablates to reject >2,700 K bow-shock plasma while CMC bank reversals keep peak deceleration near ~6.5 G and steer downrange onto USS Hornet.",
    now: `${tempK} K · ${flux.toFixed(1)} W/cm² · Load ${load.toLocaleString()} J/cm² · Ablated ${ablated.toFixed(2)} kg · ${gLoad.toFixed(2)} G (Peak ${peakG.toFixed(2)} G)`,
    means: reentry.commBlackout
      ? `S-band plasma blackout active (${flux.toFixed(1)} W/cm²) — AVCOAT shield absorbing hypersonic entry heat at ${tempK} K.`
      : tempK > 700
        ? `Heat shield radiating residual thermal load (${tempK} K; ${ablated.toFixed(2)} kg AVCOAT ablated).`
        : "Heat shield nominal — S-band telemetry link clear.",
    tone,
  };
}

export function buildReentryElsPopup(reentry: ReentryTelemetry): PopupContent {
  const droguePct = Math.round(
    Math.max(0, Math.min(1, safeFinite(reentry.drogueDeployFrac, 0))) * 100
  );
  const mainPct = Math.round(
    Math.max(0, Math.min(1, safeFinite(reentry.mainChutesDeployFrac, 0))) * 100
  );
  const tone: PopupTone =
    reentry.splashedDown || reentry.mainChutesDeployed
      ? "emerald"
      : reentry.drogueDeployed
        ? "cyan"
        : "muted";
  const badgeLabel = reentry.splashedDown
    ? "SPLASHDOWN"
    : reentry.mainChutesDeployed
      ? `3× MAINS ${mainPct}%`
      : reentry.drogueDeployed
        ? `2× DROGUES ${droguePct}%`
        : "ELS ARMED";
  return {
    category: "VEHICLE",
    title: "EARTH LANDING SYSTEM (ELS) & RECOVERY",
    badge: { label: badgeLabel, tone },
    what: "Automated barometric parachute sequencing & Pacific Ocean recovery telemetry: 2× 5.0 m conical ribbon drogues at 24,000 ft (7,315 m), 3× 25.4 m Ringsail main chutes at 10,000 ft (3,048 m), ocean splashdown detection, and surface distance to USS Hornet (CV-12).",
    howToRead:
      "Drogues stabilize subsonic descent to ~55 m/s; reefed-to-full Ringsail mains slow CM-107 to ~9.0 m/s terminal descent and automatically cut away on Pacific water contact.",
    now: `${badgeLabel} · Hornet ${formatDistance(reentry.rangeToHornetM)}${reentry.splashedDown && reentry.splashdownSpeedMps !== null ? ` · Touchdown ${formatSpeed(reentry.splashdownSpeedMps)}` : ""}`,
    means: reentry.splashedDown
      ? `Main chutes cut away on Pacific Ocean contact (${formatSpeed(reentry.splashdownSpeedMps ?? 0)}) — USS Hornet recovery zone reached!`
      : reentry.mainChutesDeployed
        ? "Three 25.4 m Ringsail main chutes carrying CM-107 gently down to the Pacific Ocean."
        : reentry.drogueDeployed
          ? "Two conical ribbon drogue chutes deployed — descending toward 10,000 ft main chute baroswitch."
          : "Earth Landing System baroswitches armed for 24,000 ft drogue mortar firing.",
    tone,
  };
}

export function buildMissionPropellantTreePopup(mission: MissionContinuityTelemetry): PopupContent {
  const p = mission.propellants;
  const lmDpsKg = Math.max(0, safeFinite(p.lmDpsFuelKg, 0) + safeFinite(p.lmDpsOxKg, 0));
  return {
    category: "VEHICLE",
    title: "UNIFIED MISSION STACK PROPELLANT TREE",
    badge: { label: "ZERO RESET", tone: "emerald" },
    what: "Tracks every propellant tank across the entire Saturn V + CSM-107 + LM-5 stack from Pad 39A T+0 through Tranquility Base touchdown, lunar ascent & docking, far-side TEI, and Pacific Ocean splashdown: S-IC, S-II, S-IVB, CSM SPS, LM DPS, and LM APS.",
    howToRead:
      "Notice S-IVB fuel is shared continuously between Earth Orbit Insertion (Burn 1) and TLI (Burn 2), CSM SPS is conserved across MCC-2, LOI-1, and far-side TEI until SM jettison, and LM-5 DPS/APS tanks ride from T+0 with zero refills or resets.",
    now: `S-IC ${formatMass(p.s1cPropKg)} · S-II ${formatMass(p.s2PropKg)} · S-IVB ${formatMass(p.s4bPropKg)} · SPS ${formatMass(p.spsPropKg)} · LM DPS ${formatMass(lmDpsKg)} · LM APS ${formatMass(p.lmApsPropKg)}`,
    means:
      "All vehicle masses and propellant budgets remain strictly conserved across every coordinate handoff across the full 195-hour Apollo 11 mission.",
    tone: "emerald",
  };
}
