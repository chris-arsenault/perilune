/** Choices and status colours shared by the desktop top bar and the phone controls. */

import type {
  CameraMode,
  GuidancePhase,
  LvdcAuthority,
  MapFocusTarget,
  MissionStageId,
  ReferenceFrameId,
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

/** Medium-high manual time-scale choices for multi-hour lunar orbital rendezvous and the surface stay. */
export const MEDIUM_WARP_TIME_SCALES: readonly number[] = [1, 4, 32, 256, 1024];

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
  if (limit > 1024) {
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

/** Ordered KSP-style 1:1 System Map focus targets cycled by `Tab` and shown in `MapFocusBar`. */
export const MAP_FOCUS_TARGETS: readonly MapFocusTarget[] = ["SYSTEM", "EARTH", "SHIP", "MOON"];

/** Recommended camera mode & optional Map focus target for the active mission regime. */
export interface RecommendedCameraState {
  readonly mode: CameraMode;
  readonly mapFocus?: MapFocusTarget;
  readonly regimeKey: string;
}

/**
 * Returns `true` when the active stage and coordinate frame support the 1:1 real-scale
 * Earth–Moon ECI System Map (`FREE_ORBIT` with `SYS / EARTH / SHIP / MOON` focus targets).
 */
export function isEciMapAvailable(
  stageId: MissionStageId,
  referenceFrame?: ReferenceFrameId
): boolean {
  return (
    stageId === "CISLUNAR_LOI" ||
    (stageId === "TEI_REENTRY_SPLASHDOWN" && referenceFrame !== "EARTH_RECOVERY_ENU")
  );
}

/**
 * Pure KSP-style camera recommendation policy:
 * - Auto-switches to 1:1 real-scale `MAP` (`FREE_ORBIT`) on long cislunar/transearth coasts
 *   and high-warp (`>= 32×`) Earth/Lunar parking orbits.
 * - Auto-switches back to close-up `CHASE` (`CHASE_ORBIT`) for burns, docking, undocking,
 *   lunar descent/ascent, launch, and atmospheric reentry.
 *
 * The returned `regimeKey` lets the UI apply transitions once per regime while respecting
 * manual user overrides within the current regime.
 */
export function computeRecommendedCameraForMissionState(
  stageId: MissionStageId,
  phase: GuidancePhase,
  timeScale: number,
  referenceFrame?: ReferenceFrameId
): RecommendedCameraState {
  if (stageId === "CISLUNAR_LOI") {
    if (phase === "TRANSLUNAR_COAST") {
      return {
        mode: "FREE_ORBIT",
        mapFocus: "SYSTEM",
        regimeKey: "CISLUNAR_LOI:TRANSLUNAR_COAST:MAP",
      };
    }
    if (phase === "EARTH_ORBIT" && timeScale >= 32) {
      return {
        mode: "FREE_ORBIT",
        mapFocus: "EARTH",
        regimeKey: "CISLUNAR_LOI:EARTH_ORBIT:MAP_COAST",
      };
    }
    if (phase === "LUNAR_ORBIT" && timeScale >= 32) {
      return {
        mode: "FREE_ORBIT",
        mapFocus: "MOON",
        regimeKey: "CISLUNAR_LOI:LUNAR_ORBIT:MAP_COAST",
      };
    }
    return {
      mode: "CHASE_ORBIT",
      regimeKey: `CISLUNAR_LOI:${phase}:CHASE`,
    };
  }

  if (stageId === "TEI_REENTRY_SPLASHDOWN") {
    if (phase === "TRANSEARTH_COAST" && referenceFrame !== "EARTH_RECOVERY_ENU") {
      return {
        mode: "FREE_ORBIT",
        mapFocus: "SYSTEM",
        regimeKey: "TEI_REENTRY_SPLASHDOWN:TRANSEARTH_COAST:MAP",
      };
    }
    return {
      mode: "CHASE_ORBIT",
      regimeKey: `TEI_REENTRY_SPLASHDOWN:${phase}:CHASE`,
    };
  }

  return {
    mode: "CHASE_ORBIT",
    regimeKey: `${stageId}:FLIGHT:CHASE`,
  };
}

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
