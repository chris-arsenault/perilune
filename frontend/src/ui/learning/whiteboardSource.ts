/**
 * Source loader and structured concept/slide metadata for Perilune's
 * Apollo 11 Mission & Vehicle Block Whiteboard.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import apollo11WhiteboardSource from "./apollo11MissionWhiteboard.arconis?raw";
import type {
  SequenceBlockAnchor,
  WhiteboardConceptMeta,
  WhiteboardSlideMeta,
} from "./whiteboardTypes";

/** Raw Arconis canvas language source for the Apollo 11 Mission & Vehicle Block Whiteboard. */
export const APOLLO11_WHITEBOARD_SOURCE: string = apollo11WhiteboardSource;

/** Full horizontal width (canvas units) of each live propellant tank bar at 100% fill. */
export const PROP_BAR_MAX_WIDTH = 260;

/** Minimum visible horizontal width (canvas units) for a non-empty propellant tank bar. */
export const PROP_BAR_MIN_WIDTH = 24;

/** Ordered mission sequence block IDs along the continuous 195-hour Apollo 11 timeline. */
export const MISSION_SEQUENCE_ORDER = [
  "seq_pad",
  "seq_ascent",
  "seq_epo",
  "seq_tli",
  "seq_tde",
  "seq_tlc",
  "seq_loi",
  "seq_undock_doi",
  "seq_pdi",
  "seq_surface",
  "seq_ascent_rndz",
  "seq_dock_jet",
  "seq_tei",
  "seq_tec",
  "seq_entry",
  "seq_splash",
] as const;

export type MissionSequenceId = (typeof MISSION_SEQUENCE_ORDER)[number] | "seq_csm_orbit";

/** World-space anchor geometry matching `apollo11MissionWhiteboard.arconis` for live marker placement. */
export const SEQUENCE_BLOCK_ANCHORS: Readonly<Record<MissionSequenceId, SequenceBlockAnchor>> = {
  seq_pad: { id: "seq_pad", label: "PAD 39A", x: 90, y: 270, width: 200, height: 84, markerY: 218 },
  seq_ascent: {
    id: "seq_ascent",
    label: "ASCENT",
    x: 318,
    y: 270,
    width: 200,
    height: 84,
    markerY: 218,
  },
  seq_epo: { id: "seq_epo", label: "EPO", x: 546, y: 270, width: 200, height: 84, markerY: 218 },
  seq_tli: { id: "seq_tli", label: "TLI", x: 774, y: 270, width: 200, height: 84, markerY: 218 },
  seq_tde: { id: "seq_tde", label: "TD&E", x: 1002, y: 270, width: 200, height: 84, markerY: 218 },
  seq_tlc: {
    id: "seq_tlc",
    label: "TRANSLUNAR",
    x: 1230,
    y: 270,
    width: 200,
    height: 84,
    markerY: 218,
  },
  seq_loi: { id: "seq_loi", label: "LOI", x: 1458, y: 270, width: 200, height: 84, markerY: 218 },
  seq_csm_orbit: {
    id: "seq_csm_orbit",
    label: "CSM SOLO",
    x: 1880,
    y: 200,
    width: 520,
    height: 84,
    markerY: 148,
  },
  seq_undock_doi: {
    id: "seq_undock_doi",
    label: "UNDOCK/DOI",
    x: 1686,
    y: 358,
    width: 200,
    height: 84,
    markerY: 306,
  },
  seq_pdi: {
    id: "seq_pdi",
    label: "DESCENT",
    x: 1914,
    y: 358,
    width: 200,
    height: 84,
    markerY: 306,
  },
  seq_surface: {
    id: "seq_surface",
    label: "SURFACE",
    x: 2142,
    y: 358,
    width: 200,
    height: 84,
    markerY: 306,
  },
  seq_ascent_rndz: {
    id: "seq_ascent_rndz",
    label: "ASCENT/RNDZ",
    x: 2370,
    y: 358,
    width: 200,
    height: 84,
    markerY: 306,
  },
  seq_dock_jet: {
    id: "seq_dock_jet",
    label: "DOCK/JETT",
    x: 2598,
    y: 270,
    width: 200,
    height: 84,
    markerY: 218,
  },
  seq_tei: { id: "seq_tei", label: "TEI", x: 2826, y: 270, width: 200, height: 84, markerY: 218 },
  seq_tec: {
    id: "seq_tec",
    label: "TRANSEARTH",
    x: 3054,
    y: 270,
    width: 200,
    height: 84,
    markerY: 218,
  },
  seq_entry: {
    id: "seq_entry",
    label: "REENTRY",
    x: 3282,
    y: 270,
    width: 200,
    height: 84,
    markerY: 218,
  },
  seq_splash: {
    id: "seq_splash",
    label: "SPLASHDOWN",
    x: 3510,
    y: 270,
    width: 200,
    height: 84,
    markerY: 218,
  },
};

/** Walkthrough presentation slides matching `deck walkthrough` (1..7) in the `.arconis` diagram. */
export const WHITEBOARD_SLIDES: readonly WhiteboardSlideMeta[] = [
  {
    id: "slide_overview",
    deck: "walkthrough",
    number: 1,
    title: "1 · Full Apollo 11 Mission Overview",
    subtitle: "All 195 hours, vehicle stack reduction, and core orbital physics on one sheet",
    focusIds: [
      "seq_frame",
      "stack_frame",
      "topic_epo",
      "topic_windows",
      "topic_deltav",
      "topic_lor_aero",
    ],
  },
  {
    id: "slide_stack",
    deck: "walkthrough",
    number: 2,
    title: "2 · Saturn V Stack Reduction & Rocket Equation",
    subtitle: "Why 2,948 tonnes at liftoff shrink to a 5.5-tonne capsule at splashdown",
    focusIds: ["stack_frame", "topic_deltav", "veh_s1c", "veh_s2", "veh_s4b", "veh_cm"],
    recommendedLab: "rocket",
  },
  {
    id: "slide_epo",
    deck: "walkthrough",
    number: 3,
    title: "3 · Launch Ascent & Why Earth Parking Orbit?",
    subtitle: "Reaching 185 km orbit, systems checkout, and lining up over the Pacific for TLI",
    focusIds: ["seq_pad", "seq_ascent", "seq_epo", "seq_tli", "topic_epo"],
    recommendedLab: "window",
  },
  {
    id: "slide_windows",
    deck: "walkthrough",
    number: 4,
    title: "4 · Launch & Maneuver Windows",
    subtitle:
      "How Earth's spin, lunar lighting, and moving orbits create four real maneuver windows",
    focusIds: ["seq_epo", "seq_tli", "seq_tlc", "seq_loi", "topic_windows"],
    recommendedLab: "window",
  },
  {
    id: "slide_lor",
    deck: "walkthrough",
    number: 5,
    title: "5 · Translunar Coast, LOI & Lunar Split",
    subtitle: "TD&E extraction, 3-day coast, far-side capture, and splitting Columbia from Eagle",
    focusIds: [
      "seq_tde",
      "seq_tlc",
      "seq_loi",
      "seq_csm_orbit",
      "seq_undock_doi",
      "seq_pdi",
      "topic_lor_aero",
    ],
  },
  {
    id: "slide_ascent",
    deck: "walkthrough",
    number: 6,
    title: "6 · Surface Stay, Ascent Window & Rendezvous",
    subtitle: "Waiting for Columbia overhead, leaving the Descent Stage, and coelliptic docking",
    focusIds: ["seq_csm_orbit", "seq_surface", "seq_ascent_rndz", "seq_dock_jet", "topic_windows"],
    recommendedLab: "window",
  },
  {
    id: "slide_return",
    deck: "walkthrough",
    number: 7,
    title: "7 · Return TEI, Aerobraking & 0.2% Coming Home",
    subtitle: "Far-side escape, jettisoning SM-107, 2,700 K AVCOAT plasma, and Pacific chutes",
    focusIds: ["seq_tei", "seq_tec", "seq_entry", "seq_splash", "topic_deltav", "topic_lor_aero"],
    recommendedLab: "rocket",
  },
];

/** Concept metadata for every interactive block, vehicle module, and topic frame on the whiteboard. */
export const WHITEBOARD_CONCEPTS: readonly WhiteboardConceptMeta[] = [
  // ---- Sequence Blocks ----
  {
    id: "seq_pad",
    title: "Pad 39A & Liftoff",
    shortLabel: "Pad 39A",
    category: "sequence",
    summary: "Five F-1 engines generate 33.85 MN to lift 2,948 tonnes off Kennedy Space Center.",
    detail:
      "Rolled out from the Vehicle Assembly Building (VAB) on the Crawler-Transporter to KSC LC-39A, Saturn V SA-506 ignites five F-1 engines over the water-sound deluge trench while four articulated hold-down clamps hold 33.85 MN of thrust until release. Umbilical swing arms and Tail Service Masts retract as the 2,948-tonne rocket (TWR 1.17) burns 2,149 tonnes of RP-1/LOX in 161.6 seconds before pitching downrange along a 72° azimuth.",
    keyTakeaway:
      "Nearly three-quarters of the entire rocket's liftoff mass is burned in the first 2.7 minutes.",
    relatedIds: ["veh_s1c", "bar_s1c", "topic_deltav"],
    recommendedSlideId: "slide_epo",
    recommendedLab: "rocket",
  },
  {
    id: "seq_ascent",
    title: "Staging Ascent (S-II & S-IVB → SECO-1)",
    shortLabel: "Staging Ascent",
    category: "sequence",
    summary:
      "S-IC drops away, LES jettisons, and liquid-hydrogen J-2 stages accelerate to 7.79 km/s.",
    detail:
      "After S-IC burnout, five high-efficiency J-2 engines on S-II (Isp 421 s) and then the single S-IVB J-2 accelerate the Apollo stack into horizontal orbital velocity. Jettisoning dead stages and the 4.2 t LES tower sheds over 175 tonnes of dry structure along the way.",
    keyTakeaway:
      "Reaching orbit is mostly about going sideways fast (7.79 km/s), not just going up.",
    relatedIds: ["veh_s2", "veh_s4b", "veh_les", "topic_deltav"],
    recommendedSlideId: "slide_stack",
    recommendedLab: "rocket",
  },
  {
    id: "seq_epo",
    title: "Earth Parking Orbit (EPO)",
    shortLabel: "Parking Orbit",
    category: "sequence",
    summary: "Apollo 11 coasts ~1.5 orbits at 185 km to verify systems and wait for TLI alignment.",
    detail:
      "Rather than firing straight for the Moon from the launchpad, Saturn V enters a circular ~185 km Earth Parking Orbit (~88 min period). Crew and Houston check out the restartable S-IVB stage while waiting for orbital position to align ahead of the moving Moon.",
    keyTakeaway:
      "Orbiting Earth first decouples pad launch timing from the exact Earth-relative TLI direction.",
    relatedIds: ["topic_epo", "live_epo_note", "seq_tli"],
    recommendedSlideId: "slide_epo",
    recommendedLab: "window",
  },
  {
    id: "seq_tli",
    title: "Trans-Lunar Injection (TLI)",
    shortLabel: "TLI Burn",
    category: "sequence",
    summary:
      "S-IVB restarts its J-2 engine for ~5.8 minutes, adding +3.15 km/s to aim ahead of the Moon.",
    detail:
      "Over Australia and the Pacific at ~2h 44m GET, the S-IVB burns its remaining ~69.7 tonnes of cryogenic LH2/LOX. Speed climbs from 7.79 km/s to ~10.8 km/s, throwing Apollo onto an elongated ellipse aimed ~39.5° ahead of the Moon's present position.",
    keyTakeaway:
      "You never aim at where the Moon is today — you aim at where it will be 3 days later.",
    relatedIds: ["veh_s4b", "bar_s4b", "topic_epo", "topic_windows"],
    recommendedSlideId: "slide_windows",
    recommendedLab: "window",
  },
  {
    id: "seq_tde",
    title: "Transposition, Docking & Extraction (TD&E)",
    shortLabel: "TD&E",
    category: "sequence",
    summary:
      "Crew throws CSM/LV SEP, flies 180° flip and hand-flown P20 docking into LM-5, then throws SIVB/LM SEP to extract Eagle.",
    detail:
      "During launch, fragile LM-5 Eagle rode tucked inside the tapered Spacecraft-LM Adapter (SLA) beneath the CSM. After TLI, the crew throws the guarded CSM/LV SEP switch, aligns under P20, and hand-flies attitude and translation controllers to dock probe-to-drogue with Eagle before throwing SIVB/LM SEP to extract it from the spent S-IVB.",
    keyTakeaway:
      "The S-IVB is now empty dead weight and is left behind on a solar/lunar-flyby trajectory.",
    relatedIds: ["veh_s4b", "veh_sm", "veh_lm_ascent", "veh_lm_descent"],
    recommendedSlideId: "slide_lor",
  },
  {
    id: "seq_tlc",
    title: "Translunar Coast (~3 Days)",
    shortLabel: "Translunar Coast",
    category: "sequence",
    summary:
      "Engines off for 72 hours as Earth's gravity steadily slows the stack toward the Moon's SOI.",
    detail:
      "Spacecraft do not keep engines running during interplanetary cruise. Apollo coasts uphill out of Earth's gravity well, rolling slowly in Passive Thermal Control ('barbecue mode') while executing a small SPS midcourse trim (MCC-2) to dial in lunar perilune.",
    keyTakeaway:
      "Gravity bends the coasting ellipse; tiny early trim burns save massive fuel later.",
    relatedIds: ["veh_sm", "bar_sps", "topic_windows"],
    recommendedSlideId: "slide_lor",
    recommendedLab: "window",
  },
  {
    id: "seq_loi",
    title: "Far-Side Lunar Orbit Insertion (LOI-1 & LOI-2)",
    shortLabel: "LOI-1 & LOI-2",
    category: "sequence",
    summary:
      "Out of radio contact behind the Moon, SPS fires LOI-1 (~890 m/s) for capture and LOI-2 two orbits later to circularize at 110 km.",
    detail:
      "Because the Moon has no atmosphere to brake against, CSM-107's AJ10-137 SPS fires retrograde on the lunar far side (LOI-1) to capture into a ~110 × 313 km ellipse, then executes a shorter circularization burn (LOI-2) two revolutions later into the ~110 km lunar orbit.",
    keyTakeaway:
      "Capture at an airless world requires burning tonnes of propulsive Δv; Earth reentry will be free.",
    relatedIds: ["veh_sm", "bar_sps", "topic_lor_aero"],
    recommendedSlideId: "slide_lor",
    recommendedLab: "rocket",
  },
  {
    id: "seq_csm_orbit",
    title: "CSM-107 Columbia Solo Lunar Orbit",
    shortLabel: "CSM Solo Orbit",
    category: "sequence",
    summary:
      "Michael Collins keeps Columbia orbiting at 110 km with the heat shield and return fuel.",
    detail:
      "Under Lunar Orbit Rendezvous (LOR), the heavy Command & Service Module never lands on the Moon. Keeping Columbia's AVCOAT heat shield, life support, and Earth-return SPS propellant in orbit saves enormous mass across every prior Saturn V stage.",
    keyTakeaway:
      "Leaving the 'return ship' in lunar orbit is what made Apollo fit on a single Saturn V.",
    relatedIds: ["veh_cm", "veh_sm", "topic_lor_aero"],
    recommendedSlideId: "slide_lor",
  },
  {
    id: "seq_undock_doi",
    title: "LM Undock & Descent Orbit Insertion (DOI)",
    shortLabel: "Undock & DOI",
    category: "sequence",
    summary:
      "Eagle deploys its four landing legs, undocks from Columbia, and drops perilune to 15.2 km.",
    detail:
      "Once separated on the lunar far side, LM-5 Eagle's deep-throttleable Descent Propulsion System performs a short retrograde burn (~23 m/s) to lower its closest approach from 110 km down to 50,000 ft (15.2 km) upstream of Tranquility Base.",
    keyTakeaway:
      "DOI uses an efficient Hohmann transfer drop so Powered Descent starts low and fast.",
    relatedIds: ["veh_lm_descent", "bar_lm_dps", "topic_windows"],
    recommendedSlideId: "slide_lor",
    recommendedLab: "window",
  },
  {
    id: "seq_pdi",
    title: "Powered Descent (P63–P66 · Tranquility Base)",
    shortLabel: "Powered Descent",
    category: "sequence",
    summary:
      "Twelve-minute DPS braking, pitchover at High Gate, and manual hover past West Crater.",
    detail:
      "Guided by Luminary 099 on the AGC (P63 Braking, P64 Approach, P66 Terminal), Eagle kills ~1.7 km/s of orbital speed while descending smoothly to Statio Tranquillitatis — surviving 1202/1201 executive alarms and skimming past a boulder-strewn crater with seconds of hover fuel left.",
    keyTakeaway:
      "Lunar landing is a pure rocket-braking problem against 1/6 g with zero aerodynamic lift.",
    relatedIds: ["veh_lm_descent", "bar_lm_dps", "topic_deltav"],
    recommendedSlideId: "slide_lor",
    recommendedLab: "rocket",
  },
  {
    id: "seq_surface",
    title: "Lunar Surface Stay & Ascent Window",
    shortLabel: "Surface Stay",
    category: "sequence",
    summary:
      "Eagle rests on Tranquility Base until Columbia sweeps into the exact overhead rendezvous phase.",
    detail:
      "Liftoff cannot happen at an arbitrary minute: Eagle must launch when CSM-107 Columbia approaches from the east so the Ascent Stage inserts into a lower, faster catching orbit below Columbia for coelliptic rendezvous.",
    keyTakeaway:
      "Even launching off the Moon obeys an orbital phase window set by the orbiting mothership.",
    relatedIds: ["seq_csm_orbit", "topic_windows", "live_windows_note"],
    recommendedSlideId: "slide_ascent",
    recommendedLab: "window",
  },
  {
    id: "seq_ascent_rndz",
    title: "Lunar Ascent & Coelliptic Rendezvous",
    shortLabel: "Ascent & Rndz",
    category: "sequence",
    summary:
      "Crew throws ABORT STAGE & ENG ARM ASC; RS-18 APS fires P12 to orbit, then P32–P35/P41 RCS burns and hand-flown TPF braking close on Columbia.",
    detail:
      "Throwing the guarded ABORT STAGE and ENG ARM ASC switches severs the 2.0-tonne Descent Stage as a launchpad and arms the 4.7-tonne Ascent Stage's non-throttleable RS-18 APS to climb to 18.3 × 87 km orbit under P12. Luminary computes P32 CSI, P33 CDH, P34 TPI (at 26.6° elevation), and P35 midcourse corrections (TPM) — executed via P41 RCS burns after crew V99/PRO — before the crew hand-flies final TPF braking and docking.",
    keyTakeaway:
      "Shedding the Descent Stage on the Moon slashes the Δv mass needed to climb back to orbit.",
    relatedIds: ["veh_lm_ascent", "bar_lm_aps", "veh_lm_descent", "topic_lor_aero"],
    recommendedSlideId: "slide_ascent",
    recommendedLab: "window",
  },
  {
    id: "seq_dock_jet",
    title: "Hard Dock & LM Jettison",
    shortLabel: "Dock & Jettison",
    category: "sequence",
    summary:
      "Crew and 21.5 kg of lunar samples transfer into Columbia; Eagle's Ascent Stage is cast off.",
    detail:
      "Once the docking tunnel latches and crew plus Moon rocks are safely inside CM-107, Eagle's Ascent Stage has finished its job. Jettisoning it removes another 2.4 tonnes of dead weight before firing the SPS engine for home.",
    keyTakeaway:
      "Every kilogram dropped before TEI directly saves SPS propellant on the homeward burn.",
    relatedIds: ["veh_lm_ascent", "veh_sm", "topic_deltav"],
    recommendedSlideId: "slide_ascent",
    recommendedLab: "rocket",
  },
  {
    id: "seq_tei",
    title: "Far-Side Trans-Earth Injection (TEI)",
    shortLabel: "Far-Side TEI",
    category: "sequence",
    summary:
      "SPS fires ~1,000 m/s behind the Moon to escape lunar gravity and aim for the Pacific corridor.",
    detail:
      "Timed to the exact far-side lunar orbital phase, Columbia's SPS accelerates out of lunar orbit onto a 60-hour return trajectory aimed at an atmospheric entry corridor only ~2.4° wide (-5.3° to -7.7° flight-path angle).",
    keyTakeaway:
      "Too shallow skips off Earth's atmosphere into space; too steep crushes the capsule with G-loads.",
    relatedIds: ["veh_sm", "bar_sps", "topic_windows"],
    recommendedSlideId: "slide_return",
    recommendedLab: "window",
  },
  {
    id: "seq_tec",
    title: "Transearth Coast (~60 hr)",
    shortLabel: "Transearth Coast",
    category: "sequence",
    summary:
      "Falling back down Earth's gravity well, accelerating toward 11.0 km/s with a small MCC-5 trim.",
    detail:
      "As Columbia drops back toward Earth over 2.5 days, Earth's gravity accelerates the spacecraft back to nearly escape velocity (~11 km/s at Entry Interface). A small midcourse burn trims the exact entry angle.",
    keyTakeaway:
      "Falling all the way from the Moon converts gravitational potential energy into 11 km/s of speed.",
    relatedIds: ["veh_sm", "veh_cm", "topic_lor_aero"],
    recommendedSlideId: "slide_return",
  },
  {
    id: "seq_entry",
    title: "SM Jettison & Atmospheric Aerobraking",
    shortLabel: "Aerobraking",
    category: "sequence",
    summary:
      "Service Module separates; CM-107's 2,700 K AVCOAT shield brakes from 11 km/s for ~0 m/s fuel.",
    detail:
      "Just before Entry Interface (121.9 km) under P62, the crew throws the guarded CM/SM SEP switch to jettison the Service Module, leaving only the 5.5-tonne Command Module. Its offset center of gravity generates L/D ≈ 0.30 lift, steered by rolling the capsule with 12 CM-RCS jets while the ablative shield dissipates massive kinetic energy into glowing plasma.",
    keyTakeaway:
      "Earth's atmosphere provides ~11 km/s of braking Δv completely free of rocket propellant.",
    relatedIds: ["veh_cm", "veh_sm", "topic_lor_aero"],
    recommendedSlideId: "slide_return",
  },
  {
    id: "seq_splash",
    title: "Parachutes & Pacific Splashdown",
    shortLabel: "Splashdown",
    category: "sequence",
    summary:
      "Two drogue chutes (7.3 km) and three 25.4 m Ringsail mains (3.0 km) set Columbia down near USS Hornet.",
    detail:
      "After hypersonic deceleration drops CM-107 to subsonic speed, two ribbon drogues stabilize the capsule before three huge Ringsail main chutes slow vertical impact to ~9.0 m/s in the Pacific Recovery Zone — completing a 195-hour voyage with 0.19% of liftoff mass.",
    keyTakeaway:
      "From 2,948 tonnes on Pad 39A, only the 5.5-tonne Command Module returns to Earth.",
    relatedIds: ["veh_cm", "stack_frame", "topic_lor_aero"],
    recommendedSlideId: "slide_return",
  },

  // ---- Vehicle Stack Blocks ----
  {
    id: "veh_les",
    title: "Launch Escape System (LES)",
    shortLabel: "LES Tower",
    category: "vehicle",
    summary:
      "4.17 t solid-rocket abort tower jettisoned at T+3:18 once safely above the dense atmosphere.",
    detail:
      "Mounted atop CM-107 on Pad 39A to pull the crew clear in a pad or early-ascent emergency. Once S-II is flying smoothly in near-vacuum, keeping 4.2 tonnes on the nose wastes precious upper-stage Δv, so it is jettisoned.",
    keyTakeaway:
      "Even 4 tonnes shed early during S-II boost pays back extra payload margin to the Moon.",
    relatedIds: ["seq_ascent", "topic_deltav"],
    recommendedSlideId: "slide_stack",
    recommendedLab: "rocket",
  },
  {
    id: "veh_cm",
    title: "CM-107 Command Module (Columbia)",
    shortLabel: "CM-107",
    category: "vehicle",
    summary:
      "5.55 t pressurized crew cabin and AVCOAT heat shield — the only 0.19% of Saturn V that returns.",
    detail:
      "Houses the three astronauts, Apollo Guidance Computer (CMC), parachutes, 12-jet CM-RCS entry thrusters, and 21.5 kg of lunar samples. Every other stage and module on the 110.6 m stack exists to deliver this 5.5-tonne cone to the Moon and safely back.",
    keyTakeaway: "Payload fraction to the lunar surface and back is under 0.2% of liftoff mass.",
    relatedIds: ["seq_entry", "seq_splash", "topic_deltav", "topic_lor_aero"],
    recommendedSlideId: "slide_stack",
    recommendedLab: "rocket",
  },
  {
    id: "veh_sm",
    title: "SM-107 Service Module (SPS)",
    shortLabel: "SM-107",
    category: "vehicle",
    summary: "24.4 t wet module carrying 18.1 t hypergolic SPS propellant for MCC, LOI, and TEI.",
    detail:
      "Powered by the restartable 91.2 kN AJ10-137 SPS (Isp 314.5 s) plus 16 Marquardt R-4D RCS jets. Supplies power, oxygen, and major lunar-orbit propulsion before being jettisoned minutes prior to Earth Entry Interface.",
    keyTakeaway:
      "Hypergolic propellants ignite reliably on contact without cryogenic boil-off over an 8-day mission.",
    relatedIds: ["bar_sps", "seq_loi", "seq_tei", "seq_entry"],
    recommendedSlideId: "slide_stack",
    recommendedLab: "rocket",
  },
  {
    id: "veh_lm_ascent",
    title: "LM-5 Eagle Ascent Stage (APS)",
    shortLabel: "LM Ascent",
    category: "vehicle",
    summary:
      "4.7 t wet lunar liftoff cabin with 2.32 t APS propellant and fixed 15.6 kN RS-18 engine.",
    detail:
      "Engineered to extreme mass minimalism — thin aluminum skins, no heat shield, no seats. After staging off the Descent Stage on Tranquility Base, it climbs straight into lunar orbit and uses 16 RCS thrusters to rendezvous and dock with Columbia.",
    keyTakeaway:
      "Because the Moon is airless and 1/6 g, Eagle's Ascent Stage needs no aerodynamic fairing.",
    relatedIds: ["bar_lm_aps", "seq_ascent_rndz", "seq_dock_jet", "topic_lor_aero"],
    recommendedSlideId: "slide_ascent",
    recommendedLab: "rocket",
  },
  {
    id: "veh_lm_descent",
    title: "LM-5 Eagle Descent Stage (DPS)",
    shortLabel: "LM Descent",
    category: "vehicle",
    summary:
      "10.2 t octagonal landing platform with 8.2 t DPS propellant and deep-throttleable TRW LMDE.",
    detail:
      "Carries four folded landing legs (deployed after lunar undocking) and the first deep-throttleable rocket engine (10%–60% + full thrust). Remains permanently at Statio Tranquillitatis as Eagle's launchpad.",
    keyTakeaway:
      "Leaving the Descent Stage behind avoids paying twice to lift its 2.0-tonne dry mass off the Moon.",
    relatedIds: ["bar_lm_dps", "seq_undock_doi", "seq_pdi", "topic_lor_aero"],
    recommendedSlideId: "slide_lor",
    recommendedLab: "rocket",
  },
  {
    id: "veh_s4b",
    title: "S-IVB Third Stage (1×J-2)",
    shortLabel: "S-IVB Stage 3",
    category: "vehicle",
    summary:
      "108.6 t LH2/LOX stage that fires twice: Burn 1 finishes Earth orbit, Burn 2 drives TLI.",
    detail:
      "After burning ~39 tonnes to finish Earth Parking Orbit insertion, S-IVB coasts ~1.5 orbits with ullage settling thrusters before restarting its J-2 engine (Isp 428.7 s) to burn ~69.7 tonnes for Trans-Lunar Injection.",
    keyTakeaway: "High-Isp liquid hydrogen (421–429 s) maximizes TLI payload mass.",
    relatedIds: ["bar_s4b", "seq_ascent", "seq_epo", "seq_tli"],
    recommendedSlideId: "slide_stack",
    recommendedLab: "rocket",
  },
  {
    id: "veh_s2",
    title: "S-II Second Stage (5×J-2)",
    shortLabel: "S-II Stage 2",
    category: "vehicle",
    summary:
      "456.1 t LH2/LOX upper core lifting Saturn V from 67 km to near-orbital altitude and speed.",
    detail:
      "Uses a common bulkhead between cryogenic liquid hydrogen and liquid oxygen tanks to keep dry mass down to just 36.2 tonnes (~7.4% structural fraction). Cuts off its center J-2 early to limit axial G-loads.",
    keyTakeaway:
      "Low structural fraction + high hydrogen Isp give S-II extraordinary Δv efficiency.",
    relatedIds: ["bar_s2", "seq_ascent", "topic_deltav"],
    recommendedSlideId: "slide_stack",
    recommendedLab: "rocket",
  },
  {
    id: "veh_s1c",
    title: "S-IC First Stage (5×F-1)",
    shortLabel: "S-IC Stage 1",
    category: "vehicle",
    summary:
      "2,149 t RP-1/LOX booster producing 33.85 MN at sea level to punch through the lower atmosphere.",
    detail:
      "Dense kerosene (RP-1) keeps tank volume compact and provides immense thrust at liftoff despite lower specific impulse (263 s SL → 304 s vac) than liquid hydrogen. Drops 130 tonnes of dry booster structure at T+161.6 s.",
    keyTakeaway:
      "Dense high-thrust propellant at liftoff + high-Isp hydrogen upper stages is classic staging optimization.",
    relatedIds: ["bar_s1c", "seq_pad", "topic_deltav"],
    recommendedSlideId: "slide_stack",
    recommendedLab: "rocket",
  },

  // ---- Deep-Dive Concept Frames ----
  {
    id: "topic_epo",
    title: "Why Orbit Earth First (EPO)?",
    shortLabel: "Why EPO?",
    category: "concept",
    summary:
      "Safe orbital checkout + pad-timing decoupling + waiting ~1.5 orbits to lead the moving Moon.",
    detail:
      "Direct ascent from KSC to the Moon would demand an impossibly tight launch window and zero margin for S-IVB checkout. Parking at 185 km lets Apollo verify every subsystem in 88-minute loops and fire TLI at the exact Earth-centered longitude that leads the Moon by ~39.5°.",
    keyTakeaway:
      "Earth Parking Orbit turns a rigid direct shot into a flexible, verifiable two-step launch.",
    relatedIds: ["seq_epo", "seq_tli", "live_epo_note"],
    recommendedSlideId: "slide_epo",
    recommendedLab: "window",
  },
  {
    id: "topic_windows",
    title: "What Is a Launch & Maneuver Window?",
    shortLabel: "Windows",
    category: "concept",
    summary:
      "Synchronizing rotating worlds, orbital planes, and lunar Sun lighting across four live burns.",
    detail:
      "Every major burn in Perilune (TLI, DOI, Lunar Ascent, and far-side TEI) waits for genuine orbital phase alignment — just as NASA flight dynamics officers solved real launch, lighting, rendezvous, and Pacific entry windows.",
    keyTakeaway:
      "Waiting for the right orbital alignment saves thousands of m/s of impossible plane-change fuel.",
    relatedIds: ["seq_tli", "seq_undock_doi", "seq_surface", "seq_tei", "live_windows_note"],
    recommendedSlideId: "slide_windows",
    recommendedLab: "window",
  },
  {
    id: "topic_deltav",
    title: "Fuel, Weight, Staging & Delta-v",
    shortLabel: "Rocket Equation",
    category: "concept",
    summary:
      "Tsiolkovsky's logarithm explains why rockets budget velocity (Δv) and must shed empty tanks.",
    detail:
      "Because required mass grows exponentially with Δv / (Isp · g0), carrying fuel to accelerate more fuel quickly hits the structural mass wall. Multi-stage rockets discard empty structure along the way, turning an impossible single-stage rocket into a feasible 2,948-tonne Saturn V.",
    keyTakeaway:
      "Test '1 Giant Tank vs. 3-Stage Saturn V' in the Rocket Equation Lab to feel the exponential cliff.",
    relatedIds: ["stack_frame", "live_mass_ledger", "live_deltav_note"],
    recommendedSlideId: "slide_stack",
    recommendedLab: "rocket",
  },
  {
    id: "topic_lor_aero",
    title: "Lunar Orbit Rendezvous & Free Aerobraking",
    shortLabel: "LOR & Aerobraking",
    category: "concept",
    summary:
      "Split in lunar orbit to avoid landing return fuel; let Earth's atmosphere brake you home for free.",
    detail:
      "LOR leaves Columbia's heavy heat shield and return propellant in lunar orbit while lightweight Eagle lands. On the way home, Earth's atmosphere and CM-107's AVCOAT shield dissipate ~11 km/s of kinetic energy into heat — avoiding the massive retro-burn required at the airless Moon.",
    keyTakeaway:
      "LOR cuts the mission mass in half; aerobraking eliminates the biggest braking burn of the trip.",
    relatedIds: ["seq_loi", "seq_csm_orbit", "seq_entry", "live_lor_aero_note"],
    recommendedSlideId: "slide_return",
  },
];

const CONCEPT_BY_ID: ReadonlyMap<string, WhiteboardConceptMeta> = new Map(
  WHITEBOARD_CONCEPTS.map((concept) => [concept.id, concept])
);

/** All interactive item IDs on the Apollo 11 Mission Whiteboard (concepts + mapped bars/notes). */
export const INTERACTIVE_CONCEPT_IDS: readonly string[] = [
  ...WHITEBOARD_CONCEPTS.map((concept) => concept.id),
  "bar_s1c",
  "bar_s2",
  "bar_s4b",
  "bar_sps",
  "bar_lm_dps",
  "bar_lm_aps",
  "tag_les",
  "tag_cm",
  "live_mass_ledger",
  "live_epo_note",
  "live_windows_note",
  "live_deltav_note",
  "live_lor_aero_note",
];

/** Look up concept explanation metadata by Arconis item ID, falling back to parent topic if applicable. */
export function getWhiteboardConcept(itemId: string): WhiteboardConceptMeta | null {
  const direct = CONCEPT_BY_ID.get(itemId);
  if (direct) {
    return direct;
  }
  // Map propellant bars and child cards cleanly to their parent concept
  if (itemId === "bar_s1c") return CONCEPT_BY_ID.get("veh_s1c") ?? null;
  if (itemId === "bar_s2") return CONCEPT_BY_ID.get("veh_s2") ?? null;
  if (itemId === "bar_s4b") return CONCEPT_BY_ID.get("veh_s4b") ?? null;
  if (itemId === "bar_sps") return CONCEPT_BY_ID.get("veh_sm") ?? null;
  if (itemId === "bar_lm_dps") return CONCEPT_BY_ID.get("veh_lm_descent") ?? null;
  if (itemId === "bar_lm_aps") return CONCEPT_BY_ID.get("veh_lm_ascent") ?? null;
  if (itemId === "tag_les") return CONCEPT_BY_ID.get("veh_les") ?? null;
  if (itemId === "tag_cm") return CONCEPT_BY_ID.get("veh_cm") ?? null;
  if (itemId === "stack_frame" || itemId === "live_mass_ledger" || itemId === "stack_footer") {
    return CONCEPT_BY_ID.get("topic_deltav") ?? null;
  }
  if (itemId === "epo_explain" || itemId === "epo_numbers" || itemId === "live_epo_note") {
    return CONCEPT_BY_ID.get("topic_epo") ?? null;
  }
  if (itemId === "windows_explain" || itemId === "windows_four" || itemId === "live_windows_note") {
    return CONCEPT_BY_ID.get("topic_windows") ?? null;
  }
  if (
    itemId === "deltav_formula" ||
    itemId === "deltav_explain" ||
    itemId === "deltav_staging" ||
    itemId === "live_deltav_note"
  ) {
    return CONCEPT_BY_ID.get("topic_deltav") ?? null;
  }
  if (itemId === "lor_explain" || itemId === "aero_explain" || itemId === "live_lor_aero_note") {
    return CONCEPT_BY_ID.get("topic_lor_aero") ?? null;
  }
  return null;
}

/**
 * Extract a map of every declared `frame` ID to its direct child item IDs
 * from raw Arconis canvas source (ignoring comments and `"""` multiline strings).
 */
export function extractWhiteboardFrameChildren(
  source: string = APOLLO11_WHITEBOARD_SOURCE
): Readonly<Record<string, readonly string[]>> {
  const childrenByFrame = new Map<string, string[]>();
  const frameStack: string[] = [];
  let inRawMultiline = false;

  for (const rawLine of source.split("\n")) {
    const trimmed = rawLine.trim();
    if (inRawMultiline) {
      if (trimmed.startsWith('"""')) {
        inRawMultiline = false;
      }
      continue;
    }
    if (trimmed.startsWith("//") || trimmed.length === 0) {
      continue;
    }

    const match = /^(node|frame|group|card|text|note|slide|band)\s+([A-Za-z0-9_-]+)/.exec(trimmed);
    const kind = match?.[1];
    const id = match?.[2];

    if (id && frameStack.length > 0) {
      const parentId = frameStack[frameStack.length - 1];
      const list = childrenByFrame.get(parentId);
      if (list) {
        list.push(id);
      } else {
        childrenByFrame.set(parentId, [id]);
      }
    }

    if (kind === "frame" && id && trimmed.endsWith("{")) {
      if (!childrenByFrame.has(id)) {
        childrenByFrame.set(id, []);
      }
      frameStack.push(id);
    } else if (trimmed === "}" && frameStack.length > 0) {
      frameStack.pop();
    }

    if (trimmed.endsWith('"""')) {
      inRawMultiline = true;
    }
  }

  const result: Record<string, readonly string[]> = {};
  for (const [frameId, children] of childrenByFrame) {
    result[frameId] = children;
  }
  return result;
}

/** Precomputed map of every Apollo 11 whiteboard frame ID to all of its child item IDs. */
export const WHITEBOARD_FRAME_CHILDREN: Readonly<Record<string, readonly string[]>> =
  extractWhiteboardFrameChildren(APOLLO11_WHITEBOARD_SOURCE);

/**
 * Expand a list of focused whiteboard IDs so that every frame ID also brightens all of
 * its descendant items (since `ArconisViewer` checks `bright.has(item.id)` per item).
 * When individual sequence blocks (`seq_*`) are focused, keeps the `seq_frame` header
 * and live telemetry banner/marker readable without brightening unrelated sequence blocks.
 */
export function expandWhiteboardBrightIds(ids: readonly string[]): string[] {
  const expanded = new Set<string>();
  let hasIndividualSequenceBlock = false;

  const visit = (id: string) => {
    if (expanded.has(id)) {
      return;
    }
    expanded.add(id);
    if (id.startsWith("seq_") && id !== "seq_frame" && id !== "seq_legend") {
      hasIndividualSequenceBlock = true;
    }
    const children = WHITEBOARD_FRAME_CHILDREN[id];
    if (children) {
      for (const childId of children) {
        visit(childId);
      }
    }
  };

  for (const id of ids) {
    visit(id);
  }

  if (hasIndividualSequenceBlock) {
    expanded.add("seq_frame");
    expanded.add("live_status_banner");
    expanded.add("live_craft_marker");
  }

  return Array.from(expanded);
}

/**
 * Extract all declared item/frame/slide/text IDs from raw Arconis canvas source.
 * Useful in tests to verify every live telemetry patch targets an actual declared diagram item.
 */
export function extractDeclaredWhiteboardIds(
  source: string = APOLLO11_WHITEBOARD_SOURCE
): Set<string> {
  const ids = new Set<string>();
  let inRawMultiline = false;
  for (const rawLine of source.split("\n")) {
    const trimmed = rawLine.trim();
    if (inRawMultiline) {
      if (trimmed.startsWith('"""')) {
        inRawMultiline = false;
      }
      continue;
    }
    if (trimmed.startsWith("//") || trimmed.length === 0) {
      continue;
    }
    const match = /^(?:node|frame|group|card|text|note|slide|band)\s+([A-Za-z0-9_-]+)/.exec(
      trimmed
    );
    if (match?.[1]) {
      ids.add(match[1]);
    }
    if (trimmed.endsWith('"""')) {
      inRawMultiline = true;
    }
  }
  return ids;
}
