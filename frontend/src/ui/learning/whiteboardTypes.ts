/**
 * Structural viewer patch and concept metadata contracts for Perilune's
 * interactive Mission Control learning whiteboards.
 *
 * Kept decoupled from `"arconis/viewer"` in Phase 2 while matching its
 * `ViewerLookPatch` / `ViewerItemPatch` / `ViewerPatchMap` contract 1:1.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

/** Visual appearance overrides applied live to an Arconis whiteboard item. */
export interface WhiteboardLookPatch {
  readonly fill?: string;
  readonly line?: string;
  readonly lineWidth?: number;
  readonly textColor?: string;
  readonly opacity?: number;
  readonly strokeOpacity?: number;
  readonly dashed?: boolean;
  readonly bold?: boolean;
}

/** Live geometry, text, visibility, and look patch for a single whiteboard item. */
export interface WhiteboardItemPatch {
  readonly name?: string;
  readonly subtitle?: string;
  readonly x?: number;
  readonly y?: number;
  readonly width?: number;
  readonly height?: number;
  readonly look?: WhiteboardLookPatch;
  readonly hidden?: boolean;
}

/** Map of stable Arconis item IDs to live whiteboard item patches. */
export type WhiteboardPatchMap = Readonly<Record<string, WhiteboardItemPatch>>;

/** Identifier of a learning whiteboard module in Perilune's Learning Studio. */
export type WhiteboardModuleId = "mission" | "agc" | "rendezvous" | "reentry";

/** Category of an interactive item on a Perilune learning whiteboard. */
export type WhiteboardConceptCategory =
  "sequence" | "vehicle" | "concept" | "live" | "hardware" | "maneuver";

/** Interactive mini-lab identifier associated with a concept, slide, or module. */
export type LearningLabId =
  "rocket" | "window" | "agc-exec" | "rendezvous-phasing" | "reentry-corridor";

/** Tab descriptor for a module's interactive mini-lab drawer. */
export interface WhiteboardLabTabSpec {
  readonly id: LearningLabId;
  readonly label: string;
  readonly shortLabel: string;
}

/** Common live-telemetry binding output produced by every learning whiteboard module. */
export interface WhiteboardModuleBindingResult {
  readonly patches: WhiteboardPatchMap;
  /** Primary item ID to fly to when Follow Live is active. */
  readonly activeFocusId: string;
  readonly activeTopicId: string;
  readonly activeSlideId: string;
  readonly recommendedLab: LearningLabId;
}

/** Rich explanatory metadata displayed when a learner clicks a whiteboard block. */
export interface WhiteboardConceptMeta {
  readonly id: string;
  readonly title: string;
  readonly shortLabel: string;
  readonly category: WhiteboardConceptCategory;
  readonly summary: string;
  readonly detail: string;
  readonly keyTakeaway: string;
  readonly relatedIds: readonly string[];
  readonly recommendedSlideId?: string;
  readonly recommendedLab?: LearningLabId;
}

/** Walkthrough slide descriptor synchronized with `deck walkthrough` in the `.arconis` file. */
export interface WhiteboardSlideMeta {
  readonly id: string;
  readonly deck: "walkthrough";
  readonly number: number;
  readonly title: string;
  readonly subtitle: string;
  readonly focusIds: readonly string[];
  readonly recommendedLab?: LearningLabId;
}

/** Fixed world-space anchor geometry for a sequence block on the whiteboard. */
export interface SequenceBlockAnchor {
  readonly id: string;
  readonly label: string;
  readonly x: number;
  readonly y: number;
  readonly width: number;
  readonly height: number;
  readonly markerY: number;
}
