/**
 * Source loader and structured concept/slide metadata for Perilune's
 * Module 03 — Apollo 11 Orbital Mechanics & Coelliptic Rendezvous Playbook.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import apollo11RendezvousWhiteboardSource from "./apollo11RendezvousWhiteboard.arconis?raw";
import { extractWhiteboardFrameChildren } from "./whiteboardSource";
import type {
  SequenceBlockAnchor,
  WhiteboardConceptMeta,
  WhiteboardSlideMeta,
} from "./whiteboardTypes";

/** Raw Arconis canvas language source for the Orbital Mechanics & Coelliptic Rendezvous Playbook. */
export const APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE: string = apollo11RendezvousWhiteboardSource;

/** Full horizontal width (canvas units) of each live orbital progress bar at 100% fill. */
export const RENDEZVOUS_BAR_MAX_WIDTH = 592;

/** Minimum visible horizontal width (canvas units) for a live orbital progress bar. */
export const RENDEZVOUS_BAR_MIN_WIDTH = 24;

/** Ordered lower-track coelliptic rendezvous step IDs. */
export const RENDEZVOUS_SEQUENCE_ORDER = [
  "orb_p12",
  "orb_csi",
  "orb_cdh",
  "orb_phase",
  "orb_tpi",
  "orb_tpf",
  "orb_dock",
] as const;

export type RendezvousSequenceId = (typeof RENDEZVOUS_SEQUENCE_ORDER)[number];

/** All orbital track block IDs (upper CSM track + 7 lower LM coelliptic rendezvous steps). */
export type RendezvousTrackId = RendezvousSequenceId | "orb_csm_track";

/** Deep-dive topic frame IDs on the Orbital Mechanics & Rendezvous whiteboard. */
export type RendezvousTopicId =
  "topic_phasing" | "topic_coelliptic" | "topic_lambert" | "topic_soi";

/** World-space anchor geometry matching `apollo11RendezvousWhiteboard.arconis` for live marker placement. */
export const RENDEZVOUS_BLOCK_ANCHORS: Readonly<Record<RendezvousTrackId, SequenceBlockAnchor>> = {
  orb_csm_track: {
    id: "orb_csm_track",
    label: "CSM ORBIT",
    x: 96,
    y: 192,
    width: 2616,
    height: 76,
    markerY: 316,
  },
  orb_p12: {
    id: "orb_p12",
    label: "P12 ASCENT",
    x: 96,
    y: 374,
    width: 376,
    height: 92,
    markerY: 316,
  },
  orb_csi: {
    id: "orb_csi",
    label: "P32 CSI",
    x: 544,
    y: 374,
    width: 376,
    height: 92,
    markerY: 316,
  },
  orb_cdh: {
    id: "orb_cdh",
    label: "P33 CDH",
    x: 992,
    y: 374,
    width: 376,
    height: 92,
    markerY: 316,
  },
  orb_phase: {
    id: "orb_phase",
    label: "COELLIPTIC",
    x: 1440,
    y: 374,
    width: 376,
    height: 92,
    markerY: 316,
  },
  orb_tpi: {
    id: "orb_tpi",
    label: "P34 TPI",
    x: 1888,
    y: 374,
    width: 376,
    height: 92,
    markerY: 316,
  },
  orb_tpf: {
    id: "orb_tpf",
    label: "P35 TPM / TPF",
    x: 2336,
    y: 374,
    width: 376,
    height: 92,
    markerY: 316,
  },
  orb_dock: {
    id: "orb_dock",
    label: "HARD DOCK",
    x: 2784,
    y: 374,
    width: 376,
    height: 92,
    markerY: 316,
  },
};

/** Walkthrough presentation slides matching `deck walkthrough` (1..6) in the `.arconis` diagram. */
export const RENDEZVOUS_WHITEBOARD_SLIDES: readonly WhiteboardSlideMeta[] = [
  {
    id: "slide_orb_overview",
    deck: "walkthrough",
    number: 1,
    title: "1 · Full Orbital & Rendezvous Playbook Overview",
    subtitle: "Coelliptic sequence, live Keplerian elements, phasing paradox, and 3-body SOI",
    focusIds: [
      "rndz_seq_frame",
      "orb_ledger_frame",
      "topic_phasing",
      "topic_coelliptic",
      "topic_lambert",
      "topic_soi",
    ],
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "slide_orb_phasing",
    deck: "walkthrough",
    number: 2,
    title: "2 · The Phasing Paradox (Lower Orbit = Faster!)",
    subtitle: "Why Eagle drops lower than Columbia to shrink its orbital period and catch up",
    focusIds: ["orb_phase", "topic_phasing"],
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "slide_orb_coelliptic",
    deck: "walkthrough",
    number: 3,
    title: "3 · Ascent, CSI, CDH & Constant Δh = 27.8 km",
    subtitle:
      "How P12, P32 CSI, and P33 CDH establish a repeatable concentric catch-up orbit below Columbia",
    focusIds: ["orb_p12", "orb_csi", "orb_cdh", "orb_phase", "topic_coelliptic"],
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "slide_orb_tpi",
    deck: "walkthrough",
    number: 4,
    title: "4 · 26.6° TPI Trigger, P35 TPM & Crew TPF Braking",
    subtitle:
      "Optical 26.6° cue, P34/P35 + P41 RCS burns on the 130° arc, and crew-flown braking & dock",
    focusIds: ["orb_tpi", "orb_tpf", "orb_dock", "topic_lambert", "topic_coelliptic"],
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "slide_orb_soi",
    deck: "walkthrough",
    number: 5,
    title: "5 · 3-Body Earth–Moon Gravity & Lunar SOI",
    subtitle: "Continuous 3-body gravity vs. switching Keplerian HUD elements at 66,183 km",
    focusIds: ["topic_soi"],
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "slide_orb_ledger",
    deck: "walkthrough",
    number: 6,
    title: "6 · Live Orbital Elements & Rendezvous Radar",
    subtitle:
      "Real-time dominant body, Ap/Pe, eccentricity, period, slant range, and TPI elevation",
    focusIds: ["orb_ledger_frame"],
    recommendedLab: "rendezvous-phasing",
  },
];

/** Concept metadata for every interactive block, ledger card, and topic frame on Module 03. */
export const RENDEZVOUS_WHITEBOARD_CONCEPTS: readonly WhiteboardConceptMeta[] = [
  // ---- Orbital Sequence Blocks ----
  {
    id: "orb_csm_track",
    title: "CSM-107 Columbia · Retrograde 110 km Target Orbit",
    shortLabel: "CSM Target Track",
    category: "sequence",
    summary:
      "Michael Collins holds Columbia in a steady 110 km circular retrograde orbit (~118.8 min period).",
    detail:
      "Because Columbia stays passively circular at ~1,629 m/s, LM-5 Eagle acts as the active chaser spacecraft. Keeping the target orbit circular simplifies every rendezvous maneuver calculation and optical backup chart.",
    keyTakeaway:
      "A stable circular target orbit lets the chaser predict closing rates with pure two-body math.",
    relatedIds: ["orb_phase", "orb_dock", "topic_phasing"],
    recommendedSlideId: "slide_orb_coelliptic",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_p12",
    title: "P12 Powered Ascent (18.3 × 87 km)",
    shortLabel: "P12 Ascent",
    category: "maneuver",
    summary:
      "RS-18 APS fires ~7 minutes off the Descent Stage, inserting Eagle into an 18.3 × 87 km orbit.",
    detail:
      "After clearing Tranquility Base vertically for ~10 seconds, Eagle pitches rapidly into a lunar gravity turn to reach 1,686 m/s horizontal velocity at 60,000 ft (18.3 km) perilune and 87 km apolune — intentionally trailing below and behind Columbia.",
    keyTakeaway:
      "Inserting low and trailing puts Eagle into a faster orbit that immediately starts catching Columbia.",
    relatedIds: ["orb_csi", "topic_lambert"],
    recommendedSlideId: "slide_orb_coelliptic",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_csi",
    title: "P32 Coelliptic Sequence Initiation (CSI)",
    shortLabel: "P32 CSI",
    category: "maneuver",
    summary:
      "Fires near first apolune (~87 km) to raise Eagle's perilune and dial in the catch-up rate.",
    detail:
      "Left untouched, Eagle's 18.3 km perilune is too eccentric for uniform coelliptic tracking. P32 CSI computes a horizontal impulse near apolune — executed as a P41 RCS burn after crew V99/PRO confirmation — to raise perilune toward ~82 km and set up constant altitude separation half an orbit later.",
    keyTakeaway:
      "CSI raises the low side of the orbit so Eagle can circularize at the exact coelliptic Δh.",
    relatedIds: ["orb_p12", "orb_cdh", "topic_coelliptic"],
    recommendedSlideId: "slide_orb_coelliptic",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_cdh",
    title: "P33 Constant Delta Height (CDH)",
    shortLabel: "P33 CDH",
    category: "maneuver",
    summary:
      "Matches apsidal lines and locks Eagle into a concentric orbit Δh = 27.8 km below Columbia.",
    detail:
      "Computed half an orbit after CSI and executed via a P41 RCS burn after crew V99/PRO, P33 CDH aligns Eagle's orbital shape with Columbia's so the altitude difference Δh remains constant (~15 nmi / 27.8 km) all the way around the Moon.",
    keyTakeaway:
      "Coelliptic flight guarantees a constant closing rate and a predictable 26.6° TPI trigger.",
    relatedIds: ["orb_csi", "orb_phase", "topic_coelliptic"],
    recommendedSlideId: "slide_orb_coelliptic",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_phase",
    title: "Coelliptic Catch-Up Phase (Lower = Faster!)",
    shortLabel: "Coelliptic Catch-Up",
    category: "sequence",
    summary:
      "At 82.2 km vs. 110 km, Eagle orbits 2.7 minutes faster per revolution and overtakes from below.",
    detail:
      "By Kepler's Third Law, a smaller semi-major axis yields a shorter period and higher orbital speed. Eagle closes on Columbia at ~0.070°/min (~36.9 m/s along-track) until Columbia rises to 26.6° above Eagle's local horizontal.",
    keyTakeaway:
      "In orbital mechanics, you catch a spacecraft ahead of you by flying lower, not thrusting straight at it.",
    relatedIds: ["orb_cdh", "orb_tpi", "topic_phasing"],
    recommendedSlideId: "slide_orb_phasing",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_tpi",
    title: "P34 Terminal Phase Initiation (TPI · 26.6° LOS)",
    shortLabel: "P34 TPI",
    category: "maneuver",
    summary:
      "When Columbia hits 26.6° elevation, Eagle fires ~7.4 m/s onto a 130° Lambert intercept arc.",
    detail:
      "Because 26.6° ≈ arctan(1/2), the geometry is simple enough to verify visually through the Crewman Optical Alignment Sight (COAS). P34 solves Lambert's boundary-value problem to intercept Columbia 130° (~43 minutes) downrange, and P41 executes the ~7.4 m/s RCS burn after crew V99/PRO.",
    keyTakeaway:
      "TPI converts coelliptic catch-up into a precision 130° transfer arc ending right beside Columbia.",
    relatedIds: ["orb_phase", "orb_tpf", "topic_coelliptic", "topic_lambert"],
    recommendedSlideId: "slide_orb_tpi",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_tpf",
    title: "P35 Midcourse Corrections (TPM) & Crew TPF Braking",
    shortLabel: "P35 TPM / TPF",
    category: "maneuver",
    summary:
      "P35 computes midcourse trims (TPM) executed by P41 RCS burns; crew hand-fly final TPF braking to station-keep.",
    detail:
      "Along the 130° Lambert transfer, P35 computes small Midcourse Corrections (TPM) executed by P41 RCS burns after crew V99/PRO confirmation. Arriving at Columbia's altitude, the crew takes over on the hand controllers for Terminal Phase Finalization (TPF) braking (~10 m/s) to null relative velocity and hover in formation.",
    keyTakeaway:
      "P35 handles midcourse trims via P41, while crew hand controllers execute final TPF braking so Eagle matches both position AND velocity.",
    relatedIds: ["orb_tpi", "orb_dock", "topic_lambert"],
    recommendedSlideId: "slide_orb_tpi",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_dock",
    title: "Lunar Orbit Hard Dock & Sample Transfer",
    shortLabel: "Hard Dock",
    category: "sequence",
    summary:
      "Columbia's probe engages Eagle's drogue at <0.1 m/s, sealing the tunnel for crew and 21.5 kg of Moon rocks.",
    detail:
      "After station-keeping inspection, Michael Collins flies CSM-107's docking probe gently into LM-5's overhead drogue. Twelve ring latches lock hard-dock, pressurizing the tunnel so Armstrong, Aldrin, and lunar sample boxes return to Columbia.",
    keyTakeaway:
      "Completing Lunar Orbit Rendezvous reunites the crew with their heat shield and Earth-return SPS.",
    relatedIds: ["orb_tpf", "orb_csm_track"],
    recommendedSlideId: "slide_orb_tpi",
    recommendedLab: "rendezvous-phasing",
  },

  // ---- Live Ledger Cards ----
  {
    id: "orb_regime_card",
    title: "Dominant Body & SOI Orbital Regime",
    shortLabel: "SOI Regime",
    category: "live",
    summary:
      "Tracks live Earth vs. Moon dominance, distance to the 66,183 km SOI, and trajectory regime.",
    detail:
      "Specific mechanical energy ε = v²/2 − μ/r immediately classifies any trajectory: negative ε with Pe ≥ 0 is a bound ORBITAL ellipse, negative ε with Pe < 0 is SUBORBITAL, and ε ≥ 0 is hyperbolic ESCAPE.",
    keyTakeaway:
      "A single sign check on orbital energy ε separates closed orbits from escape trajectories.",
    relatedIds: ["topic_soi", "bar_orb_soi", "orb_apsides_card"],
    recommendedSlideId: "slide_orb_ledger",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_apsides_card",
    title: "Live Osculating Keplerian Elements",
    shortLabel: "Keplerian Elements",
    category: "live",
    summary:
      "Real-time Apoapsis (Ap), Periapsis (Pe), eccentricity (e), period (T), and retrograde inclination.",
    detail:
      "Osculating elements describe the instantaneous two-body conic section matching the vehicle's current position and velocity vector. During Apollo 11 lunar orbit, inclination sits near 180° (westward retrograde).",
    keyTakeaway:
      "Watch Ap, Pe, and Period respond immediately during every prograde or retrograde burn.",
    relatedIds: ["topic_phasing", "orb_regime_card"],
    recommendedSlideId: "slide_orb_ledger",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "orb_radar_card",
    title: "LM Rendezvous Radar & Coelliptic Lock",
    shortLabel: "Rendezvous Radar",
    category: "live",
    summary:
      "Monitors transponder lock (≤ 740 km), slant range, range rate, Δh vs. 27.8 km, and 26.6° elevation.",
    detail:
      "Eagle's steerable X-band Rendezvous Radar tracks Columbia's transponder continuously during ascent and coelliptic flight, feeding range, range rate, and shaft/trunnion angles directly into the Luminary 099 AGC.",
    keyTakeaway:
      "Watch CSM elevation climb smoothly toward 26.6° as Eagle overtakes Columbia from below.",
    relatedIds: ["bar_orb_elev", "topic_coelliptic", "orb_tpi"],
    recommendedSlideId: "slide_orb_ledger",
    recommendedLab: "rendezvous-phasing",
  },

  // ---- Deep-Dive Concept Frames ----
  {
    id: "topic_phasing",
    title: "The Orbital Phasing Paradox ('Brake to Catch Up!')",
    shortLabel: "Phasing Paradox",
    category: "concept",
    summary:
      "Lower orbits have smaller semi-major axis a, shorter period T, and higher orbital speed v.",
    detail:
      "Because T = 2π√(a³/μ), slowing down drops your orbit lower where gravity pulls harder and the lap is shorter — so you pull ahead of a higher spacecraft. Firing forward lifts you higher and slows your angular rate!",
    keyTakeaway:
      "Experiment with Δh in the Coelliptic Phasing Lab to see how every extra km below Columbia speeds up catch-up.",
    relatedIds: ["orb_phase", "orb_csm_track", "orb_apsides_card"],
    recommendedSlideId: "slide_orb_phasing",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "topic_coelliptic",
    title: "Why Coelliptic (Δh = 27.8 km) & 26.6° TPI?",
    shortLabel: "Coelliptic & TPI",
    category: "concept",
    summary:
      "Constant Δh locks a steady closing rate and gives astronauts an optical 26.6° COAS backup trigger.",
    detail:
      "NASA designed the coelliptic rendezvous profile so human pilots could complete rendezvous even after a total computer or radar failure. Holding Δh = 27.8 km (15 nmi) fixes the TPI line-of-sight angle at 26.6° (arctan 1/2) on every flight.",
    keyTakeaway:
      "Coelliptic geometry turns complex 3D orbital interception into a standardized, crew-verifiable playbook.",
    relatedIds: ["orb_csi", "orb_cdh", "orb_tpi", "live_coelliptic_note"],
    recommendedSlideId: "slide_orb_coelliptic",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "topic_lambert",
    title: "Lambert Intercept & Gravity Turns",
    shortLabel: "Lambert & Turns",
    category: "concept",
    summary:
      "P34 solves the 2-point 130° Lambert transfer; gravity turns pitch horizontal early to beat gravity loss.",
    detail:
      "Both powered ascent and orbital intercept bend with gravity rather than fighting it head-on. Gravity turns tilt early into horizontal orbital speed, while P34 (TPI) and P35 (midcourse TPM) compute conic transfers executed by P41 RCS burns after V99/PRO before crew-flown TPF braking and docking.",
    keyTakeaway:
      "Orbit is mostly sideways velocity — and intercepting another orbiting ship means aiming along a curved conic arc.",
    relatedIds: ["orb_p12", "orb_tpi", "orb_tpf"],
    recommendedSlideId: "slide_orb_tpi",
    recommendedLab: "rendezvous-phasing",
  },
  {
    id: "topic_soi",
    title: "3-Body Gravity & Sphere of Influence (SOI)",
    shortLabel: "3-Body & SOI",
    category: "concept",
    summary:
      "Perilune integrates Earth + Moon gravity continuously; the HUD switches elements at 66,183 km.",
    detail:
      "Laplace's Sphere of Influence r_SOI ≈ d·(m_Moon / m_Earth)^(2/5) ≈ 66,183 km marks where the Moon's gravity dominates perturbations relative to Earth. While real 3-body trajectories bend smoothly across this boundary, switching reference frames at r_SOI keeps Ap/Pe readable.",
    keyTakeaway:
      "There is no invisible gravitational 'wall' at 66,183 km — only a convenient coordinate switch for humans.",
    relatedIds: ["orb_regime_card", "bar_orb_soi", "live_soi_note"],
    recommendedSlideId: "slide_orb_soi",
    recommendedLab: "rendezvous-phasing",
  },
];

const RENDEZVOUS_CONCEPT_BY_ID: ReadonlyMap<string, WhiteboardConceptMeta> = new Map(
  RENDEZVOUS_WHITEBOARD_CONCEPTS.map((concept) => [concept.id, concept])
);

/** All interactive item IDs on Module 03 (concepts + mapped bars/child cards/notes). */
export const RENDEZVOUS_INTERACTIVE_CONCEPT_IDS: readonly string[] = [
  ...RENDEZVOUS_WHITEBOARD_CONCEPTS.map((concept) => concept.id),
  "bar_orb_elev",
  "bar_orb_soi",
  "orb_bar_elev_label",
  "orb_bar_soi_label",
  "phasing_formula",
  "phasing_explain",
  "phasing_numbers",
  "coelliptic_explain",
  "coelliptic_tpi",
  "live_coelliptic_note",
  "lambert_explain",
  "gravity_turn_explain",
  "soi_formula",
  "soi_explain",
  "live_soi_note",
];

/** Look up concept explanation metadata by Arconis item ID, falling back to parent topic when needed. */
export function getRendezvousWhiteboardConcept(itemId: string): WhiteboardConceptMeta | null {
  const direct = RENDEZVOUS_CONCEPT_BY_ID.get(itemId);
  if (direct) {
    return direct;
  }
  if (itemId === "bar_orb_elev" || itemId === "orb_bar_elev_label") {
    return RENDEZVOUS_CONCEPT_BY_ID.get("orb_radar_card") ?? null;
  }
  if (itemId === "bar_orb_soi" || itemId === "orb_bar_soi_label") {
    return RENDEZVOUS_CONCEPT_BY_ID.get("topic_soi") ?? null;
  }
  if (itemId === "orb_ledger_frame" || itemId === "orb_ledger_footer") {
    return RENDEZVOUS_CONCEPT_BY_ID.get("orb_apsides_card") ?? null;
  }
  if (
    itemId === "phasing_formula" ||
    itemId === "phasing_explain" ||
    itemId === "phasing_numbers"
  ) {
    return RENDEZVOUS_CONCEPT_BY_ID.get("topic_phasing") ?? null;
  }
  if (
    itemId === "coelliptic_explain" ||
    itemId === "coelliptic_tpi" ||
    itemId === "live_coelliptic_note"
  ) {
    return RENDEZVOUS_CONCEPT_BY_ID.get("topic_coelliptic") ?? null;
  }
  if (itemId === "lambert_explain" || itemId === "gravity_turn_explain") {
    return RENDEZVOUS_CONCEPT_BY_ID.get("topic_lambert") ?? null;
  }
  if (itemId === "soi_formula" || itemId === "soi_explain" || itemId === "live_soi_note") {
    return RENDEZVOUS_CONCEPT_BY_ID.get("topic_soi") ?? null;
  }
  return null;
}

/** Precomputed map of every Module 03 frame ID to all of its child item IDs. */
export const RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN: Readonly<Record<string, readonly string[]>> =
  extractWhiteboardFrameChildren(APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE);

/**
 * Expand a list of focused Module 03 whiteboard IDs so that every frame ID also brightens
 * all of its descendant items. When individual rendezvous sequence blocks (`orb_p12`..`orb_dock`)
 * are focused, keeps `rndz_seq_frame`, `orb_live_banner`, and `orb_live_marker` readable.
 */
export function expandRendezvousBrightIds(ids: readonly string[]): string[] {
  const expanded = new Set<string>();
  let hasIndividualSequenceBlock = false;

  const visit = (id: string) => {
    if (expanded.has(id)) {
      return;
    }
    expanded.add(id);
    if (
      id === "orb_p12" ||
      id === "orb_csi" ||
      id === "orb_cdh" ||
      id === "orb_phase" ||
      id === "orb_tpi" ||
      id === "orb_tpf" ||
      id === "orb_dock" ||
      id === "orb_csm_track"
    ) {
      hasIndividualSequenceBlock = true;
    }
    const children = RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN[id];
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
    expanded.add("rndz_seq_frame");
    expanded.add("orb_live_banner");
    expanded.add("orb_live_marker");
  }

  return Array.from(expanded);
}
