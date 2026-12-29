/**
 * Dedicated Simulation Web Worker running `MissionSimulation` (opcode-level Block II
 * `AgcCpu` executing `LUMINARY-099-PERILUNE` + 6-DOF `LmPhysicsEngine`) off the UI thread.
 *
 * Uses a non-overlapping self-scheduling timer with snapshot pacing (~30 Hz) so
 * high time-warp steps never pile up or flood the main thread's message queue.
 */

import {
  DEFAULT_STAGE_ID,
  getDefaultPresetForStage,
  type MissionStageId,
  type PerturbationConfig,
  type ReferenceFrameId,
  type SimCommand,
  type SimScenarioPreset,
  type WorkerToUiMessage,
} from "../contracts";
import { createStageController, type MissionStageController } from "./stageDirector";

const TARGET_STEP_MS = 16; // ~60 Hz internal sim cadence
const MIN_YIELD_MS = 4; // Always yield so inbound UI commands are never starved
const SNAPSHOT_INTERVAL_MS = 33; // ~30 Hz max continuous telemetry emission
const MAX_WALL_DT_SEC = 0.05; // Cap wall-clock dt to prevent spiral of death on tab wake

let sim: MissionStageController | null = null;
let lastReadyStageId: MissionStageId | null = null;
let lastReadyFrameId: ReferenceFrameId | null = null;
let lastReadyRomName: string | null = null;
let loopTimer: ReturnType<typeof setTimeout> | null = null;
let lastTickWallMs = 0;
let lastEmitWallMs = 0;
let countingDown = false;

function postMsg(msg: WorkerToUiMessage): void {
  if (msg.type === "SNAPSHOT") {
    countingDown = msg.snapshot.phase === "PRE_LAUNCH" && msg.snapshot.simTimeSec < 0;
  }
  self.postMessage(msg);
}

function emitReady(activeSim: MissionStageController): void {
  lastReadyStageId = activeSim.stage.id;
  lastReadyFrameId = activeSim.stage.frame.id;
  lastReadyRomName = activeSim.rom.name;
  postMsg({
    type: "READY",
    romName: activeSim.rom.name,
    romVersion: activeSim.rom.version,
    terrainMeta: activeSim.terrainMeta,
    stage: activeSim.stage,
  });
}

function syncReadyIfStageChanged(activeSim: MissionStageController): boolean {
  if (
    activeSim.stage.id !== lastReadyStageId ||
    activeSim.stage.frame.id !== lastReadyFrameId ||
    activeSim.rom.name !== lastReadyRomName
  ) {
    emitReady(activeSim);
    return true;
  }
  return false;
}

function emitSnapshot(nowMs = performance.now()): void {
  if (!sim) return;
  lastEmitWallMs = nowMs;
  postMsg({
    type: "SNAPSHOT",
    loaded: true,
    snapshot: sim.getSnapshot(),
  });
}

function stopLoop(): void {
  if (loopTimer !== null) {
    clearTimeout(loopTimer);
    loopTimer = null;
  }
}

function scheduleNextTick(delayMs: number): void {
  stopLoop();
  loopTimer = setTimeout(runTick, Math.max(MIN_YIELD_MS, delayMs));
}

function runTick(): void {
  loopTimer = null;
  if (!sim) return;

  const tickStart = performance.now();
  if (sim.isPaused()) {
    lastTickWallMs = tickStart;
    scheduleNextTick(50);
    return;
  }

  // The clamped vehicle can catch up after a delayed frame without running
  // flight guidance. Dropping that time would desync the spoken count.
  const maxDt = countingDown && sim.getTimeScale() === 1 ? 0.25 : MAX_WALL_DT_SEC;
  const rawDt = Math.min(maxDt, Math.max(0, (tickStart - lastTickWallMs) / 1000));
  lastTickWallMs = tickStart;

  if (rawDt > 0) {
    try {
      const prevTimeScale = sim.getTimeScale();
      const scaledDt = rawDt * prevTimeScale;
      const snapshot = sim.step(scaledDt);
      const stageChanged = syncReadyIfStageChanged(sim);
      const nowAfter = performance.now();
      if (
        stageChanged ||
        nowAfter - lastEmitWallMs >= SNAPSHOT_INTERVAL_MS ||
        snapshot.timeScale !== prevTimeScale
      ) {
        lastEmitWallMs = nowAfter;
        postMsg({ type: "SNAPSHOT", snapshot });
      }
    } catch (err: unknown) {
      stopLoop();
      const message = err instanceof Error ? err.message : String(err);
      const stack = err instanceof Error ? err.stack : undefined;
      postMsg({ type: "ERROR", message, stack });
      return;
    }
  }

  const elapsed = performance.now() - tickStart;
  scheduleNextTick(Math.max(MIN_YIELD_MS, TARGET_STEP_MS - elapsed));
}

function startLoop(): void {
  if (loopTimer !== null) return;
  lastTickWallMs = performance.now();
  scheduleNextTick(TARGET_STEP_MS);
}

function activateStage(
  stageId: MissionStageId = DEFAULT_STAGE_ID,
  preset?: SimScenarioPreset,
  perturbations?: Partial<PerturbationConfig>,
  emitInitialSnapshot = true
): MissionStageController {
  const resolvedPreset = preset ?? getDefaultPresetForStage(stageId);
  const nextSim = createStageController(stageId, resolvedPreset, perturbations);
  stopLoop();
  sim = nextSim;
  emitReady(sim);
  if (emitInitialSnapshot) {
    emitSnapshot();
  }
  startLoop();
  return sim;
}

self.onmessage = (event: MessageEvent<SimCommand>): void => {
  const cmd = event.data;
  try {
    if (cmd.type === "INIT") {
      activateStage(cmd.stageId ?? DEFAULT_STAGE_ID, cmd.preset, cmd.perturbations);
      return;
    }

    if (cmd.type === "LOAD_STAGE") {
      activateStage(cmd.stageId, cmd.preset);
      return;
    }

    const activeSim = sim ?? activateStage(DEFAULT_STAGE_ID, undefined, undefined, false);

    const snapshot = activeSim.handleCommand(cmd);
    if (cmd.type === "SET_PAUSED") lastTickWallMs = performance.now();
    syncReadyIfStageChanged(activeSim);
    lastEmitWallMs = performance.now();
    postMsg({ type: "SNAPSHOT", snapshot, loaded: cmd.type === "LOAD_PRESET" });
  } catch (err: unknown) {
    const message = err instanceof Error ? err.message : String(err);
    const stack = err instanceof Error ? err.stack : undefined;
    postMsg({ type: "ERROR", message, stack });
  }
};
