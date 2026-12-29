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

/** Category of an interactive item on the Apollo 11 Mission Whiteboard. */
export type WhiteboardConceptCategory = "sequence" | "vehicle" | "concept" | "live";

/** Interactive mini-lab identifier associated with a concept or slide. */
export type LearningLabId = "rocket" | "window";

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
