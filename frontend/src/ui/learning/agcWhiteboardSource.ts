/**
 * Source loader and structured concept/slide metadata for Perilune's
 * Module 02: Inside the AGC & Information Boundaries Whiteboard.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import apollo11AgcWhiteboardSource from "./apollo11AgcWhiteboard.arconis?raw";
import { extractWhiteboardFrameChildren } from "./whiteboardSource";
import type {
  SequenceBlockAnchor,
  WhiteboardConceptMeta,
  WhiteboardSlideMeta,
} from "./whiteboardTypes";

/** Raw Arconis canvas language source for the Module 02 AGC & Information Boundaries Whiteboard. */
export const APOLLO11_AGC_WHITEBOARD_SOURCE: string = apollo11AgcWhiteboardSource;

/** Full horizontal width (canvas units) of each live AGC resource bar at 100% fill. */
export const AGC_BAR_MAX_WIDTH = 360;

/** Minimum visible horizontal width (canvas units) for a resource bar at 0% fill. */
export const AGC_BAR_MIN_WIDTH = 20;

/** Ordered main pipeline stage IDs plus the parallel Saturn V LVDC track. */
export const AGC_PIPELINE_ORDER = [
  "pipe_houston",
  "pipe_radio",
  "pipe_crew",
  "pipe_io",
  "pipe_core",
  "pipe_fsw",
  "pipe_dap",
  "pipe_actuators",
] as const;

export type AgcPipelineId = (typeof AGC_PIPELINE_ORDER)[number] | "pipe_lvdc";

/** Core monitor block IDs inside `agc_core_frame`. */
export const AGC_CORE_BLOCK_IDS = [
  "core_regs",
  "core_counters",
  "core_exec",
  "core_dsky",
  "core_dap_state",
] as const;

export type AgcCoreBlockId = (typeof AGC_CORE_BLOCK_IDS)[number];

/** Deep-dive topic frame IDs on the Module 02 AGC whiteboard. */
export type AgcWhiteboardTopicId =
  "topic_boundaries" | "topic_core_isa" | "topic_1202" | "topic_dap_plane";

/** World-space anchor geometry matching `apollo11AgcWhiteboard.arconis` for live marker placement. */
export const AGC_PIPELINE_ANCHORS: Readonly<Record<AgcPipelineId, SequenceBlockAnchor>> = {
  pipe_houston: {
    id: "pipe_houston",
    label: "HOUSTON MOCR",
    x: 80,
    y: 238,
    width: 390,
    height: 84,
    markerY: 186,
  },
  pipe_radio: {
    id: "pipe_radio",
    label: "S-BAND LINK",
    x: 544,
    y: 238,
    width: 390,
    height: 84,
    markerY: 186,
  },
  pipe_crew: {
    id: "pipe_crew",
    label: "CREW & DSKY",
    x: 1008,
    y: 238,
    width: 390,
    height: 84,
    markerY: 186,
  },
  pipe_io: {
    id: "pipe_io",
    label: "HARDWARE I/O",
    x: 1472,
    y: 238,
    width: 390,
    height: 84,
    markerY: 186,
  },
  pipe_core: {
    id: "pipe_core",
    label: "BLOCK II AGC",
    x: 1936,
    y: 238,
    width: 390,
    height: 84,
    markerY: 186,
  },
  pipe_fsw: {
    id: "pipe_fsw",
    label: "FLIGHT SOFTWARE",
    x: 2400,
    y: 238,
    width: 390,
    height: 84,
    markerY: 186,
  },
  pipe_dap: {
    id: "pipe_dap",
    label: "DIGITAL AUTOPILOT",
    x: 2864,
    y: 238,
    width: 390,
    height: 84,
    markerY: 186,
  },
  pipe_actuators: {
    id: "pipe_actuators",
    label: "ACTUATORS",
    x: 3328,
    y: 238,
    width: 390,
    height: 84,
    markerY: 186,
  },
  pipe_lvdc: {
    id: "pipe_lvdc",
    label: "IBM LVDC PRIMARY",
    x: 1936,
    y: 388,
    width: 1080,
    height: 84,
    markerY: 336,
  },
};

/** Walkthrough presentation slides matching `deck walkthrough` (1..6) in `apollo11AgcWhiteboard.arconis`. */
export const AGC_WHITEBOARD_SLIDES: readonly WhiteboardSlideMeta[] = [
  {
    id: "slide_agc_overview",
    deck: "walkthrough",
    number: 1,
    title: "1 · Full AGC & Information Flow Overview",
    subtitle:
      "End-to-end information boundaries, live Block II AGC internals, 1202 recovery, and DAP control",
    focusIds: [
      "agc_pipe_frame",
      "agc_core_frame",
      "topic_boundaries",
      "topic_core_isa",
      "topic_1202",
      "topic_dap_plane",
    ],
    recommendedLab: "agc-exec",
  },
  {
    id: "slide_agc_boundaries",
    deck: "walkthrough",
    number: 2,
    title: "2 · Real-Mission Information Boundaries",
    subtitle:
      "How Houston, S-Band light delay, crew DSKY inputs, and hardware I/O isolate flight guidance",
    focusIds: ["pipe_houston", "pipe_radio", "pipe_crew", "pipe_io", "topic_boundaries"],
    recommendedLab: "agc-exec",
  },
  {
    id: "slide_agc_core",
    deck: "walkthrough",
    number: 3,
    title: "3 · Live AGC Core, Counters & 15-Bit Architecture",
    subtitle:
      "15-bit ones'-complement registers, 2K magnetic core RAM, 36K rope ROM, and hardware counters",
    focusIds: ["agc_core_frame", "pipe_core", "pipe_fsw", "topic_core_isa"],
    recommendedLab: "agc-exec",
  },
  {
    id: "slide_agc_1202",
    deck: "walkthrough",
    number: 4,
    title: "4 · 1202 Executive Overflow & Priority BAILOUT Recovery",
    subtitle:
      "Why Rendezvous Radar cycle-stealing filled 8 Core Sets — and how BAILOUT kept Eagle landing",
    focusIds: [
      "agc_core_frame",
      "core_exec",
      "bar_exec_load",
      "bar_core_sets",
      "bar_vac_slots",
      "topic_1202",
    ],
    recommendedLab: "agc-exec",
  },
  {
    id: "slide_agc_dap",
    deck: "walkthrough",
    number: 5,
    title: "5 · Digital Autopilot Phase-Plane Control",
    subtitle:
      "100 ms T5RUPT switching parabolas, tight powered vs. wide coast deadbands, and RCS pulses",
    focusIds: ["pipe_dap", "pipe_actuators", "topic_dap_plane"],
    recommendedLab: "agc-exec",
  },
  {
    id: "slide_agc_lvdc",
    deck: "walkthrough",
    number: 6,
    title: "6 · Dual Computers: Saturn V LVDC vs Block II AGC",
    subtitle:
      "IBM LVDC + ST-124M steer Saturn V ascent & TLI while the AGC monitors in P11/P15 backup",
    focusIds: ["pipe_lvdc", "pipe_core", "pipe_fsw", "pipe_dap", "pipe_actuators"],
    recommendedLab: "agc-exec",
  },
];

/** Concept metadata for every interactive pipeline block, core monitor block, and topic frame. */
export const AGC_WHITEBOARD_CONCEPTS: readonly WhiteboardConceptMeta[] = [
  // ---- Pipeline Blocks ----
  {
    id: "pipe_houston",
    title: "Mission Control Houston (MOCR & RTCC)",
    shortLabel: "Houston MOCR",
    category: "hardware",
    summary:
      "Tracks Apollo via MSFN S-Band Doppler/range and computes burn PADs — but never flies the spacecraft directly.",
    detail:
      "Houston's Real-Time Computer Complex (IBM System/360 mainframes) fits orbital state vectors from global tracking antennas and sends maneuver PADs and digital UPRUPT state-vector uplinks (visible in the cockpit MESSAGES panel). Flight controllers voice-read PADs or uplink state vectors while all closed-loop steering remains strictly onboard.",
    keyTakeaway:
      "Houston is the strategic navigator and telemetry watchtower, never a remote joystick.",
    relatedIds: ["pipe_radio", "pipe_crew", "topic_boundaries"],
    recommendedSlideId: "slide_agc_boundaries",
  },
  {
    id: "pipe_radio",
    title: "Unified S-Band Radio Link (1.28 s Light Delay)",
    shortLabel: "S-Band Radio",
    category: "hardware",
    summary:
      "Carries voice, tracking range/Doppler, 51.2 kbps downlink telemetry, and crew-gated UPRUPT commands across 384,400 km.",
    detail:
      "At lunar distance, radio waves take ~1.28 seconds each way (~2.56 s round trip) and drop completely during lunar far-side passes (LOI and TEI) and reentry plasma blackout. Mission Control PADs arrive in the MESSAGES panel after light delay, and digital UPRUPT uplinks enter the AGC only when the crew enables UP-TLM ACCEPT.",
    keyTakeaway:
      "Light-speed delay and far-side radio blackouts forced Apollo to fly genuinely autonomous onboard guidance.",
    relatedIds: ["pipe_houston", "pipe_crew", "topic_boundaries"],
    recommendedSlideId: "slide_agc_boundaries",
  },
  {
    id: "pipe_crew",
    title: "Flight Crew, DSKY & Hand Controllers",
    shortLabel: "Crew & DSKY",
    category: "hardware",
    summary:
      "Astronauts command the AGC through Verb/Noun keystrokes (Ch 0o15/0o32) and fly attitude/redesignation via ACA/TTCA.",
    detail:
      "The 19-key Display & Keyboard (DSKY) translates human intent into 2-digit Verbs (actions) and Nouns (data registers) plus PRO/ENTR/RSET discretes. During P64/P66 landing, Armstrong shifts the aimpoint with the hand controller while the LGC keeps attitude stabilized.",
    keyTakeaway:
      "Apollo pioneered supervisory human-computer teaming: crew set goals and approve transitions while the AGC closes fast loops.",
    relatedIds: ["core_dsky", "pipe_io", "topic_boundaries"],
    recommendedSlideId: "slide_agc_boundaries",
    recommendedLab: "agc-exec",
  },
  {
    id: "pipe_io",
    title: "Hardware I/O Boundary (Channels, Counters & Interrupts)",
    shortLabel: "Hardware I/O",
    category: "hardware",
    summary:
      "Octal channels (0o05–0o33), cycle-stealing counters (PIPA/CDU/TIME/Radar), and 10 hardware interrupts isolate the CPU from physics.",
    detail:
      "The AGC never reads floating-point 'true' position or velocity. Instead, IMU accelerometers pulse PIPAX/Y/Z counters, gimbals pulse CDUX/Y/Z, radars update slant-range/Doppler counters, and the CPU writes discrete jet/throttle/display bits out over channels 0o05–0o14.",
    keyTakeaway:
      "Every sensor reading and actuator command crosses a narrow, quantized hardware register boundary.",
    relatedIds: ["core_counters", "topic_boundaries", "topic_core_isa"],
    recommendedSlideId: "slide_agc_boundaries",
  },
  {
    id: "pipe_core",
    title: "Block II AGC CPU & Magnetic Core Memory",
    shortLabel: "AGC CPU & Core",
    category: "hardware",
    summary:
      "15-bit ones'-complement processor built from ~5,600 NOR gates, 2,048 words of core RAM, and 36,864 words of hand-woven rope ROM.",
    detail:
      "Clocked at 11.7 µs per Memory Cycle Time (~85.5 kHz), the Block II AGC packed radiation-tolerant non-volatile core-rope software and deterministic real-time interrupt scheduling into 32 kg and 55 watts.",
    keyTakeaway:
      "Deterministic real-time scheduling and fault-tolerant restarts mattered far more than raw MHz.",
    relatedIds: ["core_regs", "core_exec", "topic_core_isa", "topic_1202"],
    recommendedSlideId: "slide_agc_core",
    recommendedLab: "agc-exec",
  },
  {
    id: "pipe_fsw",
    title: "Flight Software (Colossus 249 / Luminary 099)",
    shortLabel: "Flight Software",
    category: "hardware",
    summary:
      "MIT Instrumentation Lab rope software: Colossus 249 in CSM Columbia and Luminary 099 in LM Eagle.",
    detail:
      "Both images share Hal Laning's priority Executive, WAITLIST timer dispatcher, SERVICER IMU/radar navigation loop, and BAILOUT restart recovery — tailored to CSM rendezvous/reentry (Colossus) or LM Klumpp lunar landing & ascent (Luminary).",
    keyTakeaway:
      "Software engineering discipline — priority queues and restart checkpoints — rescued Apollo 11 during descent.",
    relatedIds: ["pipe_core", "core_exec", "topic_1202"],
    recommendedSlideId: "slide_agc_core",
    recommendedLab: "agc-exec",
  },
  {
    id: "pipe_dap",
    title: "Digital Autopilot (Phase-Plane Control)",
    shortLabel: "Digital Autopilot",
    category: "hardware",
    summary:
      "100 ms T5RUPT control law computing parabolic switching curves to fire RCS jets and trim engine gimbals.",
    detail:
      "Rather than firing jets continuously, the DAP tracks attitude error e and angular rate ė against e = ±d + k1·ė + k2·ė|ė|. Inside the deadband corridor jets coast; crossing the parabola schedules exact T6RUPT 0.625 ms jet-off timers.",
    keyTakeaway:
      "Phase-plane control achieves crisp attitude tracking while conserving finite hypergolic RCS propellant.",
    relatedIds: ["core_dap_state", "topic_dap_plane", "pipe_actuators"],
    recommendedSlideId: "slide_agc_dap",
    recommendedLab: "agc-exec",
  },
  {
    id: "pipe_actuators",
    title: "Vehicle Actuators (Throttle, Gimbal & RCS Jets)",
    shortLabel: "Vehicle Actuators",
    category: "hardware",
    summary:
      "Physical propulsion and attitude effectors: DPS/SPS/APS engines, gimbal drives, and 16-jet RCS quads.",
    detail:
      "Channel 0o05 fires Pitch/Yaw RCS jets, Channel 0o06 fires Roll jets, Channel 0o12 drives trim gimbals, and Channel 0o14 pulses the DPS throttle actuator. During Saturn V boost and TLI, the IBM LVDC drives the 5×F-1 and J-2 hydraulic actuators instead.",
    keyTakeaway:
      "Actuators only obey discrete electrical pulses from whichever flight computer holds command authority.",
    relatedIds: ["pipe_dap", "pipe_lvdc", "core_dap_state"],
    recommendedSlideId: "slide_agc_dap",
  },
  {
    id: "pipe_lvdc",
    title: "IBM Saturn V LVDC & ST-124M Inertial Platform",
    shortLabel: "IBM LVDC",
    category: "hardware",
    summary:
      "Triple-modular-redundant launch computer in the S-IVB Instrument Unit flying Saturn V ascent and TLI.",
    detail:
      "During launch, Earth Parking Orbit, and Trans-Lunar Injection, the IBM LVDC steers all three Saturn V stages via Iterative Guidance Mode (IGM) using the stabilized ST-124M platform while the CSM's Block II AGC monitors in P11/P15 as an independent crew backup.",
    keyTakeaway:
      "Apollo 11 flew with two distinct guidance architectures: IBM LVDC for Saturn V boost/TLI, Block II AGC for deep space & landing.",
    relatedIds: ["pipe_core", "pipe_actuators", "topic_boundaries"],
    recommendedSlideId: "slide_agc_lvdc",
  },

  // ---- Core Monitor Subsystems ----
  {
    id: "core_regs",
    title: "Block II CPU Registers & MCT Timing",
    shortLabel: "CPU Registers",
    category: "hardware",
    summary:
      "16-bit A & Q registers (with overflow bit 16), 15-bit L/EB/FB/BB bank registers, and 12-bit Z program counter.",
    detail:
      "Every basic instruction executes in 1–4 Memory Cycle Times (11.7 µs each). Interrupts save A/L/Q/Z/BB/B into erasable locations 0o0010–0o0017 so RESUME restores exact interrupted state.",
    keyTakeaway:
      "16-bit internal A and Q registers let software catch arithmetic overflow cleanly without halting.",
    relatedIds: ["pipe_core", "topic_core_isa", "core_live_ledger"],
    recommendedSlideId: "slide_agc_core",
  },
  {
    id: "core_counters",
    title: "Cycle-Stealing Hardware Counters (0o0024–0o0060)",
    shortLabel: "HW Counters",
    category: "hardware",
    summary:
      "Dedicated RAM cells incremented directly by hardware sensors via 1-MCT PINC/MINC cycle steals.",
    detail:
      "TIME1–TIME6 drive mission clocks and timer interrupts; PIPAX/Y/Z accumulate IMU velocity pulses; CDUX/Y/Z track gimbal angles; radar counters accumulate range and Doppler pulses. Unchecked Rendezvous Radar pulses here caused Apollo 11's 1202 alarms!",
    keyTakeaway:
      "Cycle-stealing counters gave fast hardware I/O — but also allowed a misconfigured radar to steal ~13% CPU.",
    relatedIds: ["pipe_io", "topic_1202", "topic_boundaries"],
    recommendedSlideId: "slide_agc_core",
    recommendedLab: "agc-exec",
  },
  {
    id: "core_exec",
    title: "Priority Executive & WAITLIST Scheduler",
    shortLabel: "Executive",
    category: "hardware",
    summary:
      "Preemptive priority queue with 8 Core Sets (1202 limit) and 5 VAC vector areas (1201 limit) plus BAILOUT restart.",
    detail:
      "Longer guidance and display jobs run under the Executive using Core Sets (and VAC areas for vector math), while short time-critical tasks dispatch from WAITLIST via T3RUPT. Saturating Core Sets triggers Alarm 1202 and flushes low-priority jobs.",
    keyTakeaway:
      "Real-time priority scheduling ensures flight-critical guidance outlives display overload.",
    relatedIds: ["bar_exec_load", "bar_core_sets", "bar_vac_slots", "topic_1202"],
    recommendedSlideId: "slide_agc_1202",
    recommendedLab: "agc-exec",
  },
  {
    id: "core_dsky",
    title: "DSKY Electroluminescent Display & Keypad",
    shortLabel: "DSKY Panel",
    category: "hardware",
    summary:
      "Channel 0o10 relay output drives PROG/VERB/NOUN and R1/R2/R3; Channel 0o11 lights caution/alarm lamps.",
    detail:
      "Because electroluminescent segments are latched via mechanical relays in the DSKY, display refreshes are scheduled as low-priority background tasks — the first jobs gracefully shed during a 1202 BAILOUT restart.",
    keyTakeaway:
      "A blanking or flashing DSKY during a 1202 alarm meant the computer was protecting guidance, not crashing.",
    relatedIds: ["pipe_crew", "topic_1202", "core_live_ledger"],
    recommendedSlideId: "slide_agc_1202",
    recommendedLab: "agc-exec",
  },
  {
    id: "core_dap_state",
    title: "Digital Autopilot State & RCS Channels (0o05–0o06)",
    shortLabel: "DAP & RCS",
    category: "hardware",
    summary:
      "Live 3-axis phase-plane error/rate telemetry mapped directly onto Pitch/Yaw (0o05) and Roll (0o06) jet discretes.",
    detail:
      "Every 100 ms T5RUPT evaluates attitude error and rate against the active deadband (0.3° tight powered vs 5.0° wide coast) and schedules precision RCS thruster firings via TIME6/T6RUPT.",
    keyTakeaway:
      "Tight deadbands hold razor-sharp burn pointing; wide deadbands conserve fuel during multi-day coasts.",
    relatedIds: ["pipe_dap", "topic_dap_plane", "live_dap_note"],
    recommendedSlideId: "slide_agc_dap",
    recommendedLab: "agc-exec",
  },

  // ---- Deep-Dive Topic Frames ----
  {
    id: "topic_boundaries",
    title: "Why Information Boundaries Matter",
    shortLabel: "Info Boundaries",
    category: "concept",
    summary:
      "No computer sees ground truth; AGC integrates IMU/radar counters across hardware boundaries while Houston advises across light delay.",
    detail:
      "Separating ground tracking (Houston), light-delayed radio (S-Band), crew supervision (DSKY), hardware registers (I/O channels & counters), and onboard closed-loop flight software explains every real Apollo operational procedure.",
    keyTakeaway:
      "Realistic spaceflight avionics is defined by what each subsystem can — and cannot — directly observe.",
    relatedIds: ["pipe_houston", "pipe_radio", "pipe_io", "live_boundaries_note"],
    recommendedSlideId: "slide_agc_boundaries",
    recommendedLab: "agc-exec",
  },
  {
    id: "topic_core_isa",
    title: "15-Bit Core Memory & Ones'-Complement CPU",
    shortLabel: "15-Bit Core ISA",
    category: "concept",
    summary:
      "15-bit + 1 parity words (+0 = 00000_8, -0 = 77777_8), 2K ferrite RAM, 36K woven rope ROM, and 11.7 µs MCT cycles.",
    detail:
      "Core-rope memory physically braided program bits through magnetic cores so cosmic rays or power drops could never erase Luminary 099. Bank registers (EB/FB/BB) and the EXTEND prefix unlocked rich double-precision orbital math inside 12-bit addresses.",
    keyTakeaway:
      "Every single word of Apollo 11's lunar landing software fit inside 36,864 words of hand-woven core rope.",
    relatedIds: ["pipe_core", "core_regs", "core_counters"],
    recommendedSlideId: "slide_agc_core",
    recommendedLab: "agc-exec",
  },
  {
    id: "topic_1202",
    title: "1202 Executive Overflow & Priority BAILOUT",
    shortLabel: "1202 Alarm",
    category: "concept",
    summary:
      "Rendezvous Radar in SLEW stole ~13% CPU; saturating 8 Core Sets triggered BAILOUT recovery that saved Tranquility Base.",
    detail:
      "When cycle-stealing counter increments pushed total load past 100%, the Executive ran out of Core Sets (1202) or VAC areas (1201). Its built-in ~10 ms BAILOUT restart dropped low-priority display monitors while preserving SERVICER, Klumpp guidance, and the 100 ms DAP.",
    keyTakeaway:
      "Test Rendezvous Radar cycle-stealing in the Executive Simulator Lab to see exactly which jobs survive a 1202 restart!",
    relatedIds: ["core_exec", "bar_exec_load", "bar_core_sets", "live_1202_note"],
    recommendedSlideId: "slide_agc_1202",
    recommendedLab: "agc-exec",
  },
  {
    id: "topic_dap_plane",
    title: "Digital Autopilot Phase-Plane Control",
    shortLabel: "DAP Phase Plane",
    category: "concept",
    summary:
      "Parabolic switching curves e = ±d + k1·ė + k2·ė|ė| balance pointing accuracy against hypergolic RCS fuel conservation.",
    detail:
      "By plotting attitude error against angular rate every 100 ms, the DAP anticipates braking distance before firing opposing jets — avoiding wasteful chatter while switching cleanly between 0.3° powered precision and 5.0° coast economy.",
    keyTakeaway:
      "Explore the interactive DAP Phase-Plane Mini-Plot in the AGC Lab to toggle tight vs. wide deadbands live.",
    relatedIds: ["pipe_dap", "core_dap_state", "live_dap_note"],
    recommendedSlideId: "slide_agc_dap",
    recommendedLab: "agc-exec",
  },
];

const AGC_CONCEPT_BY_ID: ReadonlyMap<string, WhiteboardConceptMeta> = new Map(
  AGC_WHITEBOARD_CONCEPTS.map((concept) => [concept.id, concept])
);

/** All interactive item IDs on the Module 02 AGC whiteboard (concepts + mapped bars/cards/notes). */
export const AGC_INTERACTIVE_CONCEPT_IDS: readonly string[] = [
  ...AGC_WHITEBOARD_CONCEPTS.map((concept) => concept.id),
  "bar_exec_load",
  "bar_core_sets",
  "bar_vac_slots",
  "core_live_ledger",
  "core_interrupts",
  "pipe_boundary_note",
  "live_boundaries_note",
  "live_1202_note",
  "live_dap_note",
];

/** Look up concept explanation metadata by Arconis item ID, falling back to parent topic when needed. */
export function getAgcWhiteboardConcept(itemId: string): WhiteboardConceptMeta | null {
  const direct = AGC_CONCEPT_BY_ID.get(itemId);
  if (direct) {
    return direct;
  }
  if (
    itemId === "bar_exec_load" ||
    itemId === "bar_core_sets" ||
    itemId === "bar_vac_slots" ||
    itemId === "lbl_exec_load" ||
    itemId === "lbl_core_sets" ||
    itemId === "lbl_vac_slots"
  ) {
    return AGC_CONCEPT_BY_ID.get("core_exec") ?? null;
  }
  if (
    itemId === "agc_core_frame" ||
    itemId === "core_live_ledger" ||
    itemId === "core_interrupts" ||
    itemId === "core_footer"
  ) {
    return AGC_CONCEPT_BY_ID.get("topic_core_isa") ?? null;
  }
  if (
    itemId === "pipe_boundary_note" ||
    itemId === "boundaries_explain" ||
    itemId === "boundaries_houston" ||
    itemId === "live_boundaries_note" ||
    itemId === "agc_pipe_frame"
  ) {
    return AGC_CONCEPT_BY_ID.get("topic_boundaries") ?? null;
  }
  if (itemId === "core_isa_formula" || itemId === "core_isa_memory" || itemId === "core_isa_cpu") {
    return AGC_CONCEPT_BY_ID.get("topic_core_isa") ?? null;
  }
  if (
    itemId === "alarm_1202_cause" ||
    itemId === "alarm_1202_recovery" ||
    itemId === "live_1202_note"
  ) {
    return AGC_CONCEPT_BY_ID.get("topic_1202") ?? null;
  }
  if (
    itemId === "dap_formula" ||
    itemId === "dap_explain" ||
    itemId === "dap_modes" ||
    itemId === "live_dap_note"
  ) {
    return AGC_CONCEPT_BY_ID.get("topic_dap_plane") ?? null;
  }
  return null;
}

/** Precomputed map of every Module 02 AGC whiteboard frame ID to all of its child item IDs. */
export const AGC_WHITEBOARD_FRAME_CHILDREN: Readonly<Record<string, readonly string[]>> =
  extractWhiteboardFrameChildren(APOLLO11_AGC_WHITEBOARD_SOURCE);

/**
 * Expand a list of focused AGC whiteboard IDs so every frame ID also brightens all of
 * its descendant items. When individual `pipe_*` blocks are focused, keeps the top
 * `agc_pipe_frame` header and live banner/marker readable without brightening unrelated nodes.
 */
export function expandAgcBrightIds(ids: readonly string[]): string[] {
  const expanded = new Set<string>();
  let hasIndividualPipeBlock = false;

  const visit = (id: string) => {
    if (expanded.has(id)) {
      return;
    }
    expanded.add(id);
    if (id.startsWith("pipe_") && id !== "pipe_boundary_note") {
      hasIndividualPipeBlock = true;
    }
    const children = AGC_WHITEBOARD_FRAME_CHILDREN[id];
    if (children) {
      for (const childId of children) {
        visit(childId);
      }
    }
  };

  for (const id of ids) {
    visit(id);
  }

  if (hasIndividualPipeBlock) {
    expanded.add("agc_pipe_frame");
    expanded.add("agc_live_banner");
    expanded.add("agc_live_marker");
  }

  return Array.from(expanded);
}
