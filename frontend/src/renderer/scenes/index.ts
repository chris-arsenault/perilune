/**
 * SceneDriver factory & mission-stage registry keyed by `MissionStageId`.
 */

import type { MissionStageId, ObservatorySnapshot } from "../../contracts";
import {
  isAscentStageSnapshot,
  isCislunarStageSnapshot,
  isLaunchStageSnapshot,
  isReentryStageSnapshot,
} from "../dynamicOverlay";
import { CislunarScene } from "./cislunarScene";
import { CmReentryScene } from "./cmReentryScene";
import { LunarAscentScene } from "./lunarAscentScene";
import { LunarDescentScene } from "./lunarDescentScene";
import { SaturnLaunchScene } from "./saturnLaunchScene";
import type { SceneDriver } from "./types";

export { CislunarScene } from "./cislunarScene";
export { CmReentryScene } from "./cmReentryScene";
export { LunarAscentScene } from "./lunarAscentScene";
export { LunarDescentScene } from "./lunarDescentScene";
export { SaturnLaunchScene } from "./saturnLaunchScene";
export {
  ATMOSPHERE_KIND,
  SURFACE_MATERIAL_KIND,
  SceneDrawLists,
  VOLUMETRIC_KIND,
  type AtmosphereDrawSlot,
  type AtmosphereKind,
  type BloomLineDrawSlot,
  type CompanionDrawItem,
  type CompanionGpuEntry,
  type LineDrawSlot,
  type OccluderDrawSlot,
  type SceneContext,
  type SceneDriver,
  type SceneLightingState,
  type SurfaceMaterialKind,
  type VolumetricDrawSlot,
  type VolumetricKind,
  type XrayLineDrawSlot,
} from "./types";

/** Factory registry mapping each implemented `MissionStageId` to its `SceneDriver` constructor. */
const SCENE_DRIVER_FACTORIES: Readonly<Partial<Record<MissionStageId, () => SceneDriver>>> = {
  POWERED_DESCENT: () => new LunarDescentScene(),
  LAUNCH_TLI: () => new SaturnLaunchScene(),
  CISLUNAR_LOI: () => new CislunarScene(),
  LUNAR_ASCENT_RENDEZVOUS: () => new LunarAscentScene(),
  TEI_REENTRY_SPLASHDOWN: () => new CmReentryScene(),
};

/** Resolve the active `MissionStageId` for a telemetry snapshot (null defaults to `POWERED_DESCENT`). */
export function resolveSceneStageId(snapshot: ObservatorySnapshot | null): MissionStageId {
  if (!snapshot) {
    return "POWERED_DESCENT";
  }
  if (snapshot.stage?.id) {
    return snapshot.stage.id;
  }
  if (isReentryStageSnapshot(snapshot)) {
    return "TEI_REENTRY_SPLASHDOWN";
  }
  if (isAscentStageSnapshot(snapshot)) {
    return "LUNAR_ASCENT_RENDEZVOUS";
  }
  if (isCislunarStageSnapshot(snapshot)) {
    return "CISLUNAR_LOI";
  }
  if (isLaunchStageSnapshot(snapshot)) {
    return "LAUNCH_TLI";
  }
  return "POWERED_DESCENT";
}

/** True when a dedicated `SceneDriver` is registered for `stageId`. */
export function hasSceneDriver(stageId: MissionStageId): boolean {
  return Boolean(SCENE_DRIVER_FACTORIES[stageId]);
}

/**
 * Resolve the registered `SceneDriver` stage ID for `snapshot`, falling back to
 * `"POWERED_DESCENT"` when `snapshot` targets an unregistered future stage so
 * `activeScene.stageId === resolveSceneDriverStageId(snapshot)` stays stable
 * across frames without per-frame disposal/recreation thrashing.
 */
export function resolveSceneDriverStageId(snapshot: ObservatorySnapshot | null): MissionStageId {
  const raw = resolveSceneStageId(snapshot);
  return hasSceneDriver(raw) ? raw : "POWERED_DESCENT";
}

/**
 * Instantiate the `SceneDriver` for `stageId` (falling back safely to
 * `LunarDescentScene` if a future stage does not yet have a dedicated driver).
 */
export function createSceneDriver(stageId: MissionStageId): SceneDriver {
  const factory = SCENE_DRIVER_FACTORIES[stageId];
  return factory ? factory() : new LunarDescentScene();
}
