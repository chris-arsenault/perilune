/**
 * Source loader and structured concept/slide metadata for Perilune's
 * Module 04: Apollo 11 Reentry Corridor & Energy Management Whiteboard.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import apollo11ReentryWhiteboardSource from "./apollo11ReentryWhiteboard.arconis?raw";
import { extractWhiteboardFrameChildren } from "./whiteboardSource";
import type {
  SequenceBlockAnchor,
  WhiteboardConceptMeta,
  WhiteboardSlideMeta,
} from "./whiteboardTypes";

/** Raw Arconis canvas language source for the Reentry Corridor & Energy Management Whiteboard. */
export const APOLLO11_REENTRY_WHITEBOARD_SOURCE: string = apollo11ReentryWhiteboardSource;

/** Full horizontal width (canvas units) of each live reentry gauge bar at 100% scale. */
export const ENT_BAR_MAX_WIDTH = 680;

/** Minimum visible horizontal width (canvas units) for each live reentry gauge bar. */
export const ENT_BAR_MIN_WIDTH = 24;

/** Ordered nominal Earth-return sequence block IDs from far-side TEI to Pacific splashdown. */
export const REENTRY_SEQUENCE_ORDER = [
  "ent_tei",
  "ent_tec",
  "ent_sm_jet",
  "ent_ei",
  "ent_plasma",
  "ent_drogue",
  "ent_mains",
  "ent_splash",
] as const;

/** All sequence and corridor-fork block IDs in Region 1. */
export type ReentrySequenceId = (typeof REENTRY_SEQUENCE_ORDER)[number] | "ent_skip" | "ent_steep";

/** World-space anchor geometry matching `apollo11ReentryWhiteboard.arconis` for live marker placement. */
export const REENTRY_SEQUENCE_ANCHORS: Readonly<Record<ReentrySequenceId, SequenceBlockAnchor>> = {
  ent_tei: {
    id: "ent_tei",
    label: "FAR-SIDE TEI",
    x: 80,
    y: 316,
    width: 250,
    height: 92,
    markerY: 268,
  },
  ent_tec: {
    id: "ent_tec",
    label: "TRANSEARTH",
    x: 382,
    y: 316,
    width: 276,
    height: 92,
    markerY: 268,
  },
  ent_sm_jet: {
    id: "ent_sm_jet",
    label: "SM JETTISON",
    x: 710,
    y: 316,
    width: 276,
    height: 92,
    markerY: 268,
  },
  ent_ei: {
    id: "ent_ei",
    label: "ENTRY EI",
    x: 1038,
    y: 316,
    width: 320,
    height: 92,
    markerY: 268,
  },
  ent_skip: {
    id: "ent_skip",
    label: "SKIP-OUT",
    x: 1618,
    y: 172,
    width: 470,
    height: 80,
    markerY: 268,
  },
  ent_plasma: {
    id: "ent_plasma",
    label: "PLASMA ENTRY",
    x: 1618,
    y: 316,
    width: 470,
    height: 92,
    markerY: 268,
  },
  ent_steep: {
    id: "ent_steep",
    label: "STEEP G-WALL",
    x: 1618,
    y: 452,
    width: 470,
    height: 80,
    markerY: 268,
  },
  ent_drogue: {
    id: "ent_drogue",
    label: "DROGUE CHUTES",
    x: 2166,
    y: 316,
    width: 450,
    height: 92,
    markerY: 268,
  },
  ent_mains: {
    id: "ent_mains",
    label: "MAIN CHUTES",
    x: 2694,
    y: 316,
    width: 450,
    height: 92,
    markerY: 268,
  },
  ent_splash: {
    id: "ent_splash",
    label: "SPLASHDOWN",
    x: 3222,
    y: 316,
    width: 498,
    height: 92,
    markerY: 268,
  },
};

/** Walkthrough presentation slides matching `deck walkthrough` (1..6) in `apollo11ReentryWhiteboard.arconis`. */
export const REENTRY_WHITEBOARD_SLIDES: readonly WhiteboardSlideMeta[] = [
  {
    id: "slide_ent_overview",
    deck: "walkthrough",
    number: 1,
    title: "1 · Full Reentry Corridor & Energy Overview",
    subtitle:
      "Earth return sequence, 3-way 2.4° corridor fork, live thermal/ELS ledger, and core physics",
    focusIds: [
      "ent_seq_frame",
      "ent_ledger_frame",
      "topic_energy",
      "topic_corridor",
      "topic_lifting",
      "topic_els",
    ],
    recommendedLab: "reentry-corridor",
  },
  {
    id: "slide_ent_corridor",
    deck: "walkthrough",
    number: 2,
    title: "2 · The 2.4° Entry Corridor Fork (Skip vs Nominal vs Steep)",
    subtitle: "Why γ > -5.3° skips into deep space while γ < -7.7° crushes the capsule past 12 G",
    focusIds: ["ent_ei", "ent_skip", "ent_plasma", "ent_steep", "topic_corridor"],
    recommendedLab: "reentry-corridor",
  },
  {
    id: "slide_ent_energy",
    deck: "walkthrough",
    number: 3,
    title: "3 · 60 MJ/kg Aerobraking & Sutton-Graves Heating",
    subtitle:
      "Converting 11.0 km/s of lunar-return energy into shock-layer plasma for ~0 m/s braking fuel",
    focusIds: ["ent_sm_jet", "ent_ei", "ent_plasma", "topic_energy"],
    recommendedLab: "reentry-corridor",
  },
  {
    id: "slide_ent_lifting",
    deck: "walkthrough",
    number: 4,
    title: "4 · Offset-CG Lift & Bank-Angle Steering (L/D = 0.30)",
    subtitle: "How CM-107 flies at 22° AoA and rolls its lift vector with 12 CM-RCS jets",
    focusIds: ["ent_aero_card", "ent_plasma", "topic_lifting"],
    recommendedLab: "reentry-corridor",
  },
  {
    id: "slide_ent_els",
    deck: "walkthrough",
    number: 5,
    title: "5 · Plasma Blackout, Drogues, Mains & USS Hornet",
    subtitle: "S-band radio blackout (> 15 W/cm²), 24,000 ft drogues, 10,000 ft Ringsail mains",
    focusIds: ["ent_plasma", "ent_drogue", "ent_mains", "ent_splash", "topic_els"],
    recommendedLab: "reentry-corridor",
  },
  {
    id: "slide_ent_ledger",
    deck: "walkthrough",
    number: 6,
    title: "6 · Live Thermal, Aero & ELS Telemetry Ledger",
    subtitle: "Real-time corridor angle, AVCOAT shield temperature, G-load, bank angle, and chutes",
    focusIds: ["ent_ledger_frame", "topic_energy", "topic_lifting"],
    recommendedLab: "reentry-corridor",
  },
];

/** Concept metadata for every interactive sequence block, ledger card, gauge, and topic frame. */
export const REENTRY_WHITEBOARD_CONCEPTS: readonly WhiteboardConceptMeta[] = [
  // ---- Region 1: Sequence & Corridor Fork ----
  {
    id: "ent_tei",
    title: "Far-Side Trans-Earth Injection (TEI)",
    shortLabel: "Far-Side TEI",
    category: "maneuver",
    summary:
      "SPS fires ~1,000 m/s behind the Moon at 135:23 GET to escape lunar gravity and aim for Earth.",
    detail:
      "Executed in radio blackout on the lunar far side, TEI injects CSM-107 Columbia onto a 60-hour return trajectory targeted straight into the narrow Pacific Ocean entry corridor.",
    keyTakeaway:
      "The far-side TEI burn sets up the entire homeward corridor 384,400 km before Entry Interface.",
    relatedIds: ["ent_tec", "topic_corridor", "ent_corridor_card"],
    recommendedSlideId: "slide_ent_overview",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_tec",
    title: "Transearth Coast & Midcourse Trim (MCC-5)",
    shortLabel: "Transearth Coast",
    category: "sequence",
    summary:
      "60-hour fall down Earth's gravity well with tiny SPS corridor trims to dial in γ = -6.48°.",
    detail:
      "As Columbia falls from lunar distance, Earth's gravity steadily accelerates the stack toward 11.0 km/s. A small midcourse burn (MCC-5) shifts Entry Interface flight-path angle by tenths of a degree for pennies of Δv.",
    keyTakeaway:
      "Tiny cm/s trims hours before Entry Interface guarantee safe capture inside [-7.7°, -5.3°].",
    relatedIds: ["ent_sm_jet", "ent_ei", "topic_corridor"],
    recommendedSlideId: "slide_ent_corridor",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_sm_jet",
    title: "Service Module Jettison (P62)",
    shortLabel: "SM Jettison",
    category: "sequence",
    summary:
      "Under P62 minutes before EI, crew throws CM/SM SEP to sever the Service Module and turn CM-107's blunt AVCOAT shield forward.",
    detail:
      "Once P61 corridor prep is complete, the crew throws the guarded CM/SM SEP switch under P62 to fire the pyrotechnic umbilical guillotines and separate SM-107. CM-107 switches to internal entry batteries and its 12-jet CM-RCS rings, exposing the 3.91 m ablative heat shield.",
    keyTakeaway:
      "After SM jettison, CM-107 has no main engine left — only atmospheric drag and bank-angle lift.",
    relatedIds: ["ent_ei", "topic_energy", "ent_aero_card"],
    recommendedSlideId: "slide_ent_energy",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_ei",
    title: "Entry Interface (EI · 400,000 ft / 121.9 km)",
    shortLabel: "Entry Interface",
    category: "sequence",
    summary:
      "The 121.9 km atmospheric threshold where 11.0 km/s lunar-return speed meets Earth's upper air.",
    detail:
      "At 195:03 GET, CM-107 crosses 400,000 ft at ~11.0 km/s (~Mach 36). Flight-path angle at this exact boundary decides whether Columbia skips back into space, glides safely to USS Hornet, or hits the steep G-load wall.",
    keyTakeaway:
      "Entry Interface is the 3-way fork where 2.4° of flight-path angle separates survival from loss.",
    relatedIds: ["ent_skip", "ent_plasma", "ent_steep", "topic_corridor"],
    recommendedSlideId: "slide_ent_corridor",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_skip",
    title: "Too Shallow · Atmospheric Skip-Out (γ > -5.3°)",
    shortLabel: "Skip-Out Hazard",
    category: "concept",
    summary:
      "Entering shallower than -5.3° fails to shed enough energy; the capsule skips back out into space.",
    detail:
      "At 11.0 km/s (above Earth's ~7.9 km/s circular orbital speed), centrifugal acceleration pushes the trajectory upward. If air density stays too thin, CM-107 bounces back above 121.9 km on an hours- or days-long ellipse after SM batteries and O₂ are already gone.",
    keyTakeaway:
      "Rolling to 180° full lift-down pulls CM-107 deeper to widen the shallow capture boundary.",
    relatedIds: ["ent_ei", "topic_corridor", "topic_lifting"],
    recommendedSlideId: "slide_ent_corridor",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_plasma",
    title: "Hypersonic Plasma & Lifting Bank (L/D = 0.30)",
    shortLabel: "Hypersonic Plasma",
    category: "sequence",
    summary:
      "Detached ~2,700 K bow shock burns off 60 MJ/kg while COLOSSUS-249 bank rolls steer toward USS Hornet.",
    detail:
      "Between 75 km and 35 km altitude, CM-107 experiences ~6.5 G deceleration, ~300–450 W/cm² peak stagnation heating, and a 3–4 minute S-band radio blackout while COLOSSUS-249 flies P61–P65 and P67 in real Block II AGC opcodes (from its UPRUPT state vector, with no P66 ballistic phase) to modulate roll bank angle toward the Pacific recovery point.",
    keyTakeaway:
      "Blunt-body aerobraking converts 11 km/s of kinetic energy into heat in the air, not in the cabin.",
    relatedIds: ["topic_energy", "topic_lifting", "ent_thermal_card", "ent_aero_card"],
    recommendedSlideId: "slide_ent_energy",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_steep",
    title: "Too Steep · >12 G Deceleration Wall (γ < -7.7°)",
    shortLabel: "Steep G-Wall",
    category: "concept",
    summary:
      "Plunging steeper than -7.7° slams CM-107 into dense lower air too fast, exceeding 12 G.",
    detail:
      "Because atmospheric density doubles roughly every 5–7 km of altitude loss, diving steeply drives dynamic pressure, deceleration, and Sutton-Graves heat flux violently upward before velocity has had time to bleed off.",
    keyTakeaway:
      "Commanding 0° full lift-up helps arrest a steep plunge, but beyond -7.7° the G-wall is lethal.",
    relatedIds: ["ent_ei", "topic_corridor", "bar_ent_gload"],
    recommendedSlideId: "slide_ent_corridor",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_drogue",
    title: "Drogue Parachutes (24,000 ft · 2× Conical Ribbon)",
    shortLabel: "Drogue Chutes",
    category: "hardware",
    summary:
      "Two 5.0 m conical ribbon drogues deploy at 7.3 km to stabilize tumble and brake to subsonic speed.",
    detail:
      "After hypersonic plasma clears and the forward heat shield jettisons, mortar-fired drogue chutes orient CM-107 heat-shield-down and cut descent speed from ~140 m/s to ~75 m/s so the main canopies can safely open.",
    keyTakeaway:
      "Drogues bridge the gap between high-speed aerodynamics and fragile giant main parachutes.",
    relatedIds: ["ent_mains", "topic_els", "bar_ent_chutes"],
    recommendedSlideId: "slide_ent_els",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_mains",
    title: "Main Parachutes (10,000 ft · 3× Ringsail)",
    shortLabel: "Main Chutes",
    category: "hardware",
    summary:
      "Three 25.4 m Ringsail canopies open reefed, then disreef to slow descent to ~9.0 m/s.",
    detail:
      "Pilot chutes extract three orange-and-white Ringsail mains with 1,220 m² combined effective drag area. Reefing lines restrict initial inflation for several seconds to prevent canopy shred and excessive opening shock.",
    keyTakeaway:
      "Reefed inflation smooths the parachute opening jolt; CM-107 could even survive on just two mains.",
    relatedIds: ["ent_drogue", "ent_splash", "topic_els", "bar_ent_chutes"],
    recommendedSlideId: "slide_ent_els",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_splash",
    title: "Pacific Splashdown (USS Hornet CV-12)",
    shortLabel: "Splashdown",
    category: "sequence",
    summary:
      "CM-107 touches down at ~9.0 m/s near 13°19' N, 169°09' W in the Pacific Recovery Zone.",
    detail:
      "At water impact, main chutes automatically disconnect to keep trade winds from dragging the capsule. Upright flotation bags right CM-107 as Navy frogmen and helicopters from USS Hornet CV-12 arrive.",
    keyTakeaway:
      "Guided lifting entry placed Apollo 11 within sight of the recovery carrier after 384,400 km.",
    relatedIds: ["ent_mains", "topic_els", "ent_corridor_card"],
    recommendedSlideId: "slide_ent_els",
    recommendedLab: "reentry-corridor",
  },

  // ---- Region 2: Live Ledger Cards ----
  {
    id: "ent_corridor_card",
    title: "Live Entry Corridor & Targeting Card",
    shortLabel: "Corridor Ledger",
    category: "live",
    summary:
      "Tracks live/predicted Entry Interface angle γ against the [-7.7°, -5.3°] corridor and range to USS Hornet.",
    detail:
      "Compares instantaneous or coast-predicted flight-path angle against Apollo 11's -6.48° target and both skip-out and steep-G boundaries, plus vacuum perigee and surface distance to the Pacific recovery beacon.",
    keyTakeaway:
      "Watch how tiny predicted γ shifts before EI determine your entire atmospheric deceleration profile.",
    relatedIds: ["ent_ei", "topic_corridor", "live_corridor_note"],
    recommendedSlideId: "slide_ent_ledger",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_thermal_card",
    title: "Live Thermal Protection & Blackout Card",
    shortLabel: "Thermal Ledger",
    category: "live",
    summary:
      "Displays real-time stagnation heat flux, cumulative heat load, AVCOAT temp, ablated mass, and blackout.",
    detail:
      "Grounded in Sutton-Graves convective heating plus superorbital air radiation on CM-107's 4.69 m spherical nose radius, showing exactly when ionized plasma crosses the 15 W/cm² S-band blackout threshold.",
    keyTakeaway:
      "AVCOAT chars and ablates away heat at ~18 MJ/kg so the aluminum inner cabin stays cool.",
    relatedIds: ["bar_ent_heat", "topic_energy", "topic_els"],
    recommendedSlideId: "slide_ent_ledger",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "ent_aero_card",
    title: "Live Aerodynamics, Bank & ELS Card",
    shortLabel: "Aero & Bank Ledger",
    category: "live",
    summary:
      "Monitors Mach number, dynamic pressure q, G-load/peak G, actual vs commanded bank angle, L/D, and CM-RCS.",
    detail:
      "Shows how COLOSSUS-249 runs real Block II AGC opcodes through P61–P65 and P67 (using its UPRUPT state vector, with no P66 ballistic phase) to roll CM-107 with 12 CM-RCS jets, modulating vertical lift L·cos(φ) all the way to chute deployment.",
    keyTakeaway:
      "Roll bank angle is CM-107's only steering wheel during hypersonic entry — zero wings required.",
    relatedIds: ["bar_ent_gload", "bar_ent_chutes", "topic_lifting"],
    recommendedSlideId: "slide_ent_lifting",
    recommendedLab: "reentry-corridor",
  },

  // ---- Region 3: Deep-Dive Concept Frames ----
  {
    id: "topic_energy",
    title: "Free Aerobraking: 60 MJ/kg Into Heat",
    shortLabel: "60 MJ/kg Aerobraking",
    category: "concept",
    summary:
      "11.0 km/s lunar return packs ~2× LEO energy; a detached bow shock dumps ~98% into air for ~0 m/s fuel.",
    detail:
      "Kinetic energy scales as v² (~60.5 MJ/kg at 11.0 km/s vs ~30.4 MJ/kg at 7.8 km/s), while Sutton-Graves stagnation heat flux scales as √(ρ/R_n)·v³. A wide blunt nose (R_n = 4.69 m) pushes the shock wave away from the hull so most thermal energy washes downstream.",
    keyTakeaway:
      "Bluntness saves the spacecraft: sharp needles melt, while blunt shields detach the bow shock.",
    relatedIds: ["ent_plasma", "ent_thermal_card", "live_energy_note"],
    recommendedSlideId: "slide_ent_energy",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "topic_corridor",
    title: "The Razor-Thin 2.4° Entry Corridor",
    shortLabel: "2.4° Corridor",
    category: "concept",
    summary:
      "Only a 2.4° slice (-7.7° to -5.3°) at 121.9 km avoids skipping into space or exceeding 12 G.",
    detail:
      "From lunar distance (384,400 km), threading -6.48° ± 1.2° corresponds to hitting a ~40 km vertical band around Earth. Lifting aerodynamics (L/D = 0.30) widened this corridor compared to a purely ballistic capsule.",
    keyTakeaway:
      "Without CM-107's L/D = 0.30 lift, Apollo's survivable lunar-return corridor would be fatally narrow.",
    relatedIds: ["ent_ei", "ent_skip", "ent_steep", "live_corridor_note"],
    recommendedSlideId: "slide_ent_corridor",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "topic_lifting",
    title: "Offset-CG Lift & Bank-Angle Steering (L/D = 0.30)",
    shortLabel: "Lifting Bank",
    category: "concept",
    summary:
      "CM-107 trims at 22° AoA to create L/D = 0.30 lift; rolling 0°–180° steers downrange & crossrange.",
    detail:
      "Offsetting the cabin's center of mass causes the symmetric cone to fly slightly cocked into the hypersonic wind. Rolling around the velocity vector directs lift up (0°, longer glide & lower G), sideways (±90°, crossrange turn), or down (180°, dive short & prevent skip-out).",
    keyTakeaway:
      "Changing bank angle from 0° lift-up to 180° lift-down shifts splashdown range by thousands of kilometers.",
    relatedIds: ["ent_plasma", "ent_aero_card", "live_lifting_note"],
    recommendedSlideId: "slide_ent_lifting",
    recommendedLab: "reentry-corridor",
  },
  {
    id: "topic_els",
    title: "S-Band Plasma Blackout & Earth Landing System",
    shortLabel: "Blackout & ELS",
    category: "concept",
    summary:
      "Ionized air blocks 2.2 GHz S-band radio above 15 W/cm²; staged drogues and Ringsail mains land safely.",
    detail:
      "Peak hypersonic shock heating strips electrons off nitrogen and oxygen molecules, forming a conductive plasma sheath that reflects S-band radio for ~3–4 minutes. Once subsonic, 2 drogues at 24,000 ft and 3 reefed Ringsail mains at 10,000 ft bring CM-107 safely to the Pacific.",
    keyTakeaway:
      "Communication silence during peak heating is expected physics, not a radio failure.",
    relatedIds: ["ent_drogue", "ent_mains", "ent_splash", "live_els_note"],
    recommendedSlideId: "slide_ent_els",
    recommendedLab: "reentry-corridor",
  },
];

const REENTRY_CONCEPT_BY_ID: ReadonlyMap<string, WhiteboardConceptMeta> = new Map(
  REENTRY_WHITEBOARD_CONCEPTS.map((concept) => [concept.id, concept])
);

/** All interactive item IDs on the Reentry Corridor & Energy Management Whiteboard. */
export const REENTRY_INTERACTIVE_CONCEPT_IDS: readonly string[] = [
  ...REENTRY_WHITEBOARD_CONCEPTS.map((concept) => concept.id),
  "bar_ent_heat",
  "bar_ent_gload",
  "bar_ent_chutes",
  "tag_ent_heat",
  "tag_ent_gload",
  "tag_ent_chutes",
  "live_energy_note",
  "live_corridor_note",
  "live_lifting_note",
  "live_els_note",
];

/** Look up concept explanation metadata by Arconis item ID, falling back to parent topic/card. */
export function getReentryWhiteboardConcept(itemId: string): WhiteboardConceptMeta | null {
  const direct = REENTRY_CONCEPT_BY_ID.get(itemId);
  if (direct) {
    return direct;
  }
  if (itemId === "bar_ent_heat" || itemId === "tag_ent_heat") {
    return REENTRY_CONCEPT_BY_ID.get("ent_thermal_card") ?? null;
  }
  if (itemId === "bar_ent_gload" || itemId === "tag_ent_gload") {
    return REENTRY_CONCEPT_BY_ID.get("ent_aero_card") ?? null;
  }
  if (itemId === "bar_ent_chutes" || itemId === "tag_ent_chutes") {
    return REENTRY_CONCEPT_BY_ID.get("topic_els") ?? null;
  }
  if (itemId === "ent_ledger_frame" || itemId === "ent_ledger_footer") {
    return REENTRY_CONCEPT_BY_ID.get("ent_corridor_card") ?? null;
  }
  if (
    itemId === "energy_formula" ||
    itemId === "energy_explain" ||
    itemId === "energy_shield" ||
    itemId === "live_energy_note"
  ) {
    return REENTRY_CONCEPT_BY_ID.get("topic_energy") ?? null;
  }
  if (
    itemId === "corridor_explain" ||
    itemId === "corridor_numbers" ||
    itemId === "live_corridor_note"
  ) {
    return REENTRY_CONCEPT_BY_ID.get("topic_corridor") ?? null;
  }
  if (
    itemId === "lifting_formula" ||
    itemId === "lifting_cg" ||
    itemId === "lifting_bank" ||
    itemId === "live_lifting_note"
  ) {
    return REENTRY_CONCEPT_BY_ID.get("topic_lifting") ?? null;
  }
  if (itemId === "els_blackout" || itemId === "els_chutes" || itemId === "live_els_note") {
    return REENTRY_CONCEPT_BY_ID.get("topic_els") ?? null;
  }
  return null;
}

/** Precomputed map of every Reentry Whiteboard frame ID to all of its child item IDs. */
export const REENTRY_WHITEBOARD_FRAME_CHILDREN: Readonly<Record<string, readonly string[]>> =
  extractWhiteboardFrameChildren(APOLLO11_REENTRY_WHITEBOARD_SOURCE);

const NON_SEQUENCE_ENT_IDS = new Set([
  "ent_seq_frame",
  "ent_seq_legend",
  "ent_live_banner",
  "ent_live_marker",
  "ent_ledger_frame",
  "ent_corridor_card",
  "ent_thermal_card",
  "ent_aero_card",
  "ent_bars_header",
  "ent_ledger_footer",
]);

/**
 * Expand a list of focused whiteboard IDs so that every frame ID also brightens all of
 * its descendant items. When individual sequence/fork blocks (`ent_*`) are focused, keeps
 * `ent_seq_frame`, `ent_live_banner`, and `ent_live_marker` readable without brightening
 * unrelated sequence blocks.
 */
export function expandReentryBrightIds(ids: readonly string[]): string[] {
  const expanded = new Set<string>();
  let hasIndividualSequenceBlock = false;
  let hasIndividualLedgerCard = false;

  const visit = (id: string) => {
    if (expanded.has(id)) {
      return;
    }
    expanded.add(id);
    if (id.startsWith("ent_") && !NON_SEQUENCE_ENT_IDS.has(id)) {
      hasIndividualSequenceBlock = true;
    }
    if (id === "ent_corridor_card" || id === "ent_thermal_card" || id === "ent_aero_card") {
      hasIndividualLedgerCard = true;
    }
    const children = REENTRY_WHITEBOARD_FRAME_CHILDREN[id];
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
    expanded.add("ent_seq_frame");
    expanded.add("ent_live_banner");
    expanded.add("ent_live_marker");
  }
  if (hasIndividualLedgerCard) {
    expanded.add("ent_ledger_frame");
  }

  return Array.from(expanded);
}
