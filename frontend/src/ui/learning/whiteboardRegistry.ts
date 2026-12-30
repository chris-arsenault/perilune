/**
 * Pure multi-module Learning Studio registry uniting all 4 interactive
 * Apollo 11 Mission Control whiteboards and their live telemetry bindings.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { ObservatorySnapshot } from "../../contracts";
import { buildAgcWhiteboardPatches } from "./agcWhiteboardBindings";
import {
  AGC_INTERACTIVE_CONCEPT_IDS,
  AGC_WHITEBOARD_SLIDES,
  APOLLO11_AGC_WHITEBOARD_SOURCE,
  expandAgcBrightIds,
  getAgcWhiteboardConcept,
} from "./agcWhiteboardSource";
import { buildMissionWhiteboardPatches } from "./missionWhiteboardBindings";
import { buildReentryWhiteboardPatches } from "./reentryWhiteboardBindings";
import {
  APOLLO11_REENTRY_WHITEBOARD_SOURCE,
  REENTRY_INTERACTIVE_CONCEPT_IDS,
  REENTRY_WHITEBOARD_SLIDES,
  expandReentryBrightIds,
  getReentryWhiteboardConcept,
} from "./reentryWhiteboardSource";
import { buildRendezvousWhiteboardPatches } from "./rendezvousWhiteboardBindings";
import {
  APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE,
  RENDEZVOUS_INTERACTIVE_CONCEPT_IDS,
  RENDEZVOUS_WHITEBOARD_SLIDES,
  expandRendezvousBrightIds,
  getRendezvousWhiteboardConcept,
} from "./rendezvousWhiteboardSource";
import {
  APOLLO11_WHITEBOARD_SOURCE,
  INTERACTIVE_CONCEPT_IDS,
  WHITEBOARD_SLIDES,
  expandWhiteboardBrightIds,
  getWhiteboardConcept,
} from "./whiteboardSource";
import type {
  LearningLabId,
  WhiteboardConceptMeta,
  WhiteboardLabTabSpec,
  WhiteboardModuleBindingResult,
  WhiteboardModuleId,
  WhiteboardSlideMeta,
} from "./whiteboardTypes";

/** Complete declarative descriptor for one Learning Studio whiteboard module. */
export interface WhiteboardModuleDescriptor {
  readonly id: WhiteboardModuleId;
  readonly numberLabel: string;
  readonly title: string;
  readonly fullTitle: string;
  readonly shortLabel: string;
  readonly subtitle: string;
  readonly source: string;
  readonly slides: readonly WhiteboardSlideMeta[];
  readonly interactiveIds: readonly string[];
  readonly labs: readonly WhiteboardLabTabSpec[];
  readonly defaultLab: LearningLabId;
  readonly hintText: string;
  readonly buildBinding: (snapshot: ObservatorySnapshot | null) => WhiteboardModuleBindingResult;
  readonly expandBrightIds: (ids: readonly string[]) => string[];
  readonly getConcept: (id: string) => WhiteboardConceptMeta | null;
}

function buildMissionModuleBinding(
  snapshot: ObservatorySnapshot | null
): WhiteboardModuleBindingResult {
  const result = buildMissionWhiteboardPatches(snapshot);
  return {
    patches: result.patches,
    activeFocusId: result.activeSequenceId,
    activeTopicId: result.activeTopicId,
    activeSlideId: result.activeSlideId,
    recommendedLab: result.recommendedLab,
  };
}

const MISSION_MODULE: WhiteboardModuleDescriptor = {
  id: "mission",
  numberLabel: "01",
  title: "Mission & Stack",
  fullTitle: "APOLLO 11 · MISSION & STACK",
  shortLabel: "01 MISSION",
  subtitle: "MODULE 01 · BLOCK NOTATION & SATURN V STACK",
  source: APOLLO11_WHITEBOARD_SOURCE,
  slides: WHITEBOARD_SLIDES,
  interactiveIds: INTERACTIVE_CONCEPT_IDS,
  labs: [
    { id: "rocket", label: "ROCKET EQUATION", shortLabel: "ROCKET EQ" },
    { id: "window", label: "LAUNCH & TLI WINDOWS", shortLabel: "WINDOWS" },
  ],
  defaultLab: "rocket",
  hintText:
    "Click any mission block, vehicle stage, or physics card to inspect · Drag to pan · Ctrl+Scroll to zoom",
  buildBinding: buildMissionModuleBinding,
  expandBrightIds: expandWhiteboardBrightIds,
  getConcept: getWhiteboardConcept,
};

const AGC_MODULE: WhiteboardModuleDescriptor = {
  id: "agc",
  numberLabel: "02",
  title: "AGC & Info Flow",
  fullTitle: "APOLLO 11 · AGC & INFO FLOW",
  shortLabel: "02 AGC",
  subtitle: "MODULE 02 · BLOCK II CPU, 1202 ALARM & DAP PHASE PLANE",
  source: APOLLO11_AGC_WHITEBOARD_SOURCE,
  slides: AGC_WHITEBOARD_SLIDES,
  interactiveIds: AGC_INTERACTIVE_CONCEPT_IDS,
  labs: [{ id: "agc-exec", label: "1202 EXEC & DAP LAB", shortLabel: "1202 / DAP" }],
  defaultLab: "agc-exec",
  hintText:
    "Click any pipeline block, AGC core register, or 1202/DAP card to inspect · Drag to pan · Ctrl+Scroll to zoom",
  buildBinding: buildAgcWhiteboardPatches,
  expandBrightIds: expandAgcBrightIds,
  getConcept: getAgcWhiteboardConcept,
};

const RENDEZVOUS_MODULE: WhiteboardModuleDescriptor = {
  id: "rendezvous",
  numberLabel: "03",
  title: "Orbits & Rendezvous",
  fullTitle: "APOLLO 11 · ORBITS & RENDEZVOUS",
  shortLabel: "03 ORBITS",
  subtitle: "MODULE 03 · COELLIPTIC PHASING, 26.6° TPI & 3-BODY SOI",
  source: APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE,
  slides: RENDEZVOUS_WHITEBOARD_SLIDES,
  interactiveIds: RENDEZVOUS_INTERACTIVE_CONCEPT_IDS,
  labs: [{ id: "rendezvous-phasing", label: "COELLIPTIC & TPI LAB", shortLabel: "TPI PHASING" }],
  defaultLab: "rendezvous-phasing",
  hintText:
    "Click any rendezvous burn, radar card, or orbital physics block to inspect · Drag to pan · Ctrl+Scroll to zoom",
  buildBinding: buildRendezvousWhiteboardPatches,
  expandBrightIds: expandRendezvousBrightIds,
  getConcept: getRendezvousWhiteboardConcept,
};

const REENTRY_MODULE: WhiteboardModuleDescriptor = {
  id: "reentry",
  numberLabel: "04",
  title: "Reentry Corridor",
  fullTitle: "APOLLO 11 · REENTRY CORRIDOR",
  shortLabel: "04 REENTRY",
  subtitle: "MODULE 04 · 2.4° ENTRY CORRIDOR, AVCOAT THERMAL & LIFTING BANK",
  source: APOLLO11_REENTRY_WHITEBOARD_SOURCE,
  slides: REENTRY_WHITEBOARD_SLIDES,
  interactiveIds: REENTRY_INTERACTIVE_CONCEPT_IDS,
  labs: [{ id: "reentry-corridor", label: "REENTRY CORRIDOR LAB", shortLabel: "CORRIDOR LAB" }],
  defaultLab: "reentry-corridor",
  hintText:
    "Click any return stage, corridor fork, or thermal/bank card to inspect · Drag to pan · Ctrl+Scroll to zoom",
  buildBinding: buildReentryWhiteboardPatches,
  expandBrightIds: expandReentryBrightIds,
  getConcept: getReentryWhiteboardConcept,
};

/** Ordered catalog of all 4 Learning Studio whiteboards (01..04). */
export const WHITEBOARD_MODULES: readonly WhiteboardModuleDescriptor[] = [
  MISSION_MODULE,
  AGC_MODULE,
  RENDEZVOUS_MODULE,
  REENTRY_MODULE,
];

const WHITEBOARD_MODULE_MAP: Readonly<Record<WhiteboardModuleId, WhiteboardModuleDescriptor>> = {
  mission: MISSION_MODULE,
  agc: AGC_MODULE,
  rendezvous: RENDEZVOUS_MODULE,
  reentry: REENTRY_MODULE,
};

/** Look up a Learning Studio module descriptor by stable module ID. */
export function getWhiteboardModule(id: WhiteboardModuleId): WhiteboardModuleDescriptor {
  return WHITEBOARD_MODULE_MAP[id];
}

/**
 * Recommend the whiteboard module most relevant to the live simulation telemetry.
 * Surfaces Module 02 (`agc`) immediately on any active DSKY alarm or Executive overload
 * (>= 85% CPU load), otherwise maps cleanly from the active mission leg.
 */
export function recommendWhiteboardModuleForSnapshot(
  snapshot: ObservatorySnapshot | null
): WhiteboardModuleId {
  if (!snapshot) {
    return "mission";
  }

  const alarmCode = snapshot.agc.dsky.alarmCode;
  const execLoadPct = snapshot.agc.execLoadPct;
  if (
    (alarmCode !== null && Number.isFinite(alarmCode)) ||
    (Number.isFinite(execLoadPct) && execLoadPct >= 85)
  ) {
    return "agc";
  }

  switch (snapshot.stage.id) {
    case "LAUNCH_TLI":
    case "CISLUNAR_LOI":
      return "mission";
    case "POWERED_DESCENT":
      return "agc";
    case "LUNAR_ASCENT_RENDEZVOUS":
      return "rendezvous";
    case "TEI_REENTRY_SPLASHDOWN":
      return "reentry";
  }
}
