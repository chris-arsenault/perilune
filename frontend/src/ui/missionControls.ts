/** Choices and status colours shared by the desktop top bar and the phone controls. */

import type {
  GuidancePhase,
  LvdcAuthority,
  MissionStageId,
  SimScenarioPreset,
  VehicleState6Dof,
} from "../contracts";
import {
  SELECTABLE_STAGE_IDS,
  STAGE_UI_META,
  getStageUiMeta,
  type StageCameraMeta,
  type StageOverlayMeta,
} from "./stageRegistry";

type StatusTone = "cyan" | "amber" | "emerald" | "crimson" | "muted";

export interface StageSwitchChoice {
  readonly id: MissionStageId;
  readonly label: string;
  readonly defaultPreset: SimScenarioPreset;
  readonly accentClass: string;
}

export const MISSION_STAGES: readonly StageSwitchChoice[] = SELECTABLE_STAGE_IDS.map((id) => {
  const meta = STAGE_UI_META[id];
  return {
    id,
    label: meta.descriptor.shortLabel,
    defaultPreset: meta.defaultPreset,
    accentClass: meta.stageAccentClass,
  };
});

export const PRESETS: readonly SimScenarioPreset[] =
  STAGE_UI_META.POWERED_DESCENT.descriptor.presets;

export function presetsForStage(stageId: MissionStageId): readonly SimScenarioPreset[] {
  return getStageUiMeta(stageId).descriptor.presets;
}

export function camerasForStage(stageId: MissionStageId): readonly StageCameraMeta[] {
  return getStageUiMeta(stageId).cameras;
}

export function overlaysForStage(stageId: MissionStageId): readonly StageOverlayMeta[] {
  return getStageUiMeta(stageId).overlays;
}

export const TIME_SCALES: readonly number[] = [0.25, 1, 2, 4, 8, 16];

/** Medium-high manual time-scale choices for multi-hour lunar orbital rendezvous stages (up to 256×). */
export const MEDIUM_WARP_TIME_SCALES: readonly number[] = [1, 4, 16, 64, 256];

/** High-warp manual time-scale choices for multi-day cislunar transfer stages. */
export const HIGH_WARP_TIME_SCALES: readonly number[] = [1, 8, 64, 512, 4096];

/** Return manual time-scale buttons appropriate for the active stage's `maxTimeScale`. */
export function timeScalesForStage(
  stageId: MissionStageId,
  maxTimeScale?: number
): readonly number[] {
  const limit =
    maxTimeScale !== undefined && Number.isFinite(maxTimeScale) && maxTimeScale > 0
      ? maxTimeScale
      : getStageUiMeta(stageId).descriptor.maxTimeScale;
  if (limit > 256) {
    return HIGH_WARP_TIME_SCALES;
  }
  if (limit > 16) {
    return MEDIUM_WARP_TIME_SCALES;
  }
  return TIME_SCALES;
}

export function formatAutoScale(scale: number): string {
  if (!Number.isFinite(scale) || scale <= 0) {
    return "1×";
  }
  const rounded = Math.round(scale);
  if (Math.abs(scale - rounded) < 0.05) {
    return `${rounded}×`;
  }
  if (scale < 1) {
    return `${Number(scale.toFixed(2))}×`;
  }
  return `${Number(scale.toFixed(1))}×`;
}

export const CAMERAS: readonly StageCameraMeta[] = STAGE_UI_META.POWERED_DESCENT.cameras;

export const OVERLAY_ITEMS: readonly StageOverlayMeta[] = STAGE_UI_META.POWERED_DESCENT.overlays;

export function touchdownStatusTone(status: VehicleState6Dof["touchdownStatus"]): StatusTone {
  switch (status) {
    case "LANDED_NOMINAL":
      return "emerald";
    case "CONTACT_LIGHT":
      return "cyan";
    case "LANDED_HARD":
      return "amber";
    case "CRASHED":
    case "ABORTED":
      return "crimson";
    default:
      return "muted";
  }
}

export function lvdcAuthorityBadge(authority: LvdcAuthority): {
  label: string;
  tone: StatusTone;
} {
  switch (authority) {
    case "LVDC_PRIMARY":
      return { label: "LVDC PRI", tone: "cyan" };
    case "CMC_BACKUP":
      return { label: "CMC BKUP", tone: "amber" };
    case "DETACHED":
      return { label: "CMC PRI", tone: "emerald" };
  }
}

export function guidancePhaseTone(phase: GuidancePhase): StatusTone {
  switch (phase) {
    case "P68_LANDED":
    case "EARTH_ORBIT":
    case "LUNAR_ORBIT":
    case "SURFACE_STAY":
    case "DOCKED_LUNAR_ORBIT":
    case "MAIN_CHUTES":
    case "SPLASHDOWN":
      return "emerald";
    case "ABORT":
    case "ENTRY_PLASMA":
      return "crimson";
    case "P66_TERMINAL":
    case "TDE_DOCKING":
    case "LM_UNDOCKING":
    case "TPF_BRAKING":
    case "LUNAR_DOCKING":
    case "SM_JETTISON":
    case "ENTRY_INTERFACE":
      return "amber";
    case "DOI_BURN":
    case "ASCENT_BURN":
    case "CSI_BURN":
    case "CDH_BURN":
    case "TPI_BURN":
    case "TEI_BURN":
    case "MCC_RETURN_BURN":
    case "DROGUE_DEPLOY":
      return "cyan";
    case "PRE_LAUNCH":
    case "TRANSLUNAR_COAST":
    case "ASCENT_ORBIT":
    case "LM_JETTISON":
    case "TRANSEARTH_COAST":
      return "muted";
    default:
      return "cyan";
  }
}
