/**
 * SceneDriver factory & mission-stage registry keyed by `MissionStageId`.
 */

import type { MissionStageId, ObservatorySnapshot } from "../../contracts";
import { isLaunchStageSnapshot } from "../dynamicOverlay";
import { LunarDescentScene } from "./lunarDescentScene";
import { SaturnLaunchScene } from "./saturnLaunchScene";
import type { SceneDriver } from "./types";

export { LunarDescentScene } from "./lunarDescentScene";
export { SaturnLaunchScene } from "./saturnLaunchScene";
export {
  SceneDrawLists,
  type BloomLineDrawSlot,
  type CompanionDrawItem,
  type CompanionGpuEntry,
  type LineDrawSlot,
  type OccluderDrawSlot,
  type SceneContext,
  type SceneDriver,
  type XrayLineDrawSlot,
} from "./types";

/** Factory registry mapping each implemented `MissionStageId` to its `SceneDriver` constructor. */
const SCENE_DRIVER_FACTORIES: Readonly<Partial<Record<MissionStageId, () => SceneDriver>>> = {
  POWERED_DESCENT: () => new LunarDescentScene(),
  LAUNCH_TLI: () => new SaturnLaunchScene(),
};

/** Resolve the active `MissionStageId` for a telemetry snapshot (null defaults to `POWERED_DESCENT`). */
export function resolveSceneStageId(snapshot: ObservatorySnapshot | null): MissionStageId {
  if (!snapshot) {
    return "POWERED_DESCENT";
  }
  if (isLaunchStageSnapshot(snapshot)) {
    return "LAUNCH_TLI";
  }
  return snapshot.stage?.id ?? "POWERED_DESCENT";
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
