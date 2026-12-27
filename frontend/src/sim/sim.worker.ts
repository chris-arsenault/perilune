/**
 * Dedicated Simulation Web Worker running `MissionSimulation` (opcode-level Block II
 * `AgcCpu` executing `LUMINARY-099-PERILUNE` + 6-DOF `LmPhysicsEngine`) off the UI thread.
 *
 * Uses a non-overlapping self-scheduling timer with snapshot pacing (~30 Hz) so
 * high time-warp steps never pile up or flood the main thread's message queue.
 */

import type { SimCommand, WorkerToUiMessage } from "../contracts";
import { createStageController, type MissionStageController } from "./stageDirector";

const TARGET_STEP_MS = 16; // ~60 Hz internal sim cadence
const MIN_YIELD_MS = 4; // Always yield so inbound UI commands are never starved
const SNAPSHOT_INTERVAL_MS = 33; // ~30 Hz max continuous telemetry emission
const MAX_WALL_DT_SEC = 0.05; // Cap wall-clock dt to prevent spiral of death on tab wake

let sim: MissionStageController | null = null;
let loopTimer: ReturnType<typeof setTimeout> | null = null;
let lastTickWallMs = 0;
let lastEmitWallMs = 0;

function postMsg(msg: WorkerToUiMessage): void {
  self.postMessage(msg);
}

function emitSnapshot(nowMs = performance.now()): void {
  if (!sim) return;
  lastEmitWallMs = nowMs;
  postMsg({
    type: "SNAPSHOT",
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

  const rawDt = Math.min(MAX_WALL_DT_SEC, Math.max(0, (tickStart - lastTickWallMs) / 1000));
  lastTickWallMs = tickStart;

  if (rawDt > 0) {
    try {
      const prevTimeScale = sim.getTimeScale();
      const scaledDt = rawDt * prevTimeScale;
      const snapshot = sim.step(scaledDt);
      const nowAfter = performance.now();
      if (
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

self.onmessage = (event: MessageEvent<SimCommand>): void => {
  const cmd = event.data;
  try {
    if (cmd.type === "INIT") {
      const stageId = cmd.stageId ?? "LAUNCH_TLI";
      const preset = cmd.preset ?? (stageId === "LAUNCH_TLI" ? "LAUNCH_FULL" : "PDI_FULL");
      const nextSim = createStageController(stageId, preset, cmd.perturbations);
      stopLoop();
      sim = nextSim;
      postMsg({
        type: "READY",
        romName: sim.rom.name,
        romVersion: sim.rom.version,
        terrainMeta: sim.terrainMeta,
        stage: sim.stage,
      });
      emitSnapshot();
      startLoop();
      return;
    }

    if (cmd.type === "LOAD_STAGE") {
      const nextSim = createStageController(cmd.stageId, cmd.preset);
      stopLoop();
      sim = nextSim;
      postMsg({
        type: "READY",
        romName: sim.rom.name,
        romVersion: sim.rom.version,
        terrainMeta: sim.terrainMeta,
        stage: sim.stage,
      });
      emitSnapshot();
      startLoop();
      return;
    }

    if (!sim) {
      sim = createStageController("LAUNCH_TLI", "LAUNCH_FULL");
      postMsg({
        type: "READY",
        romName: sim.rom.name,
        romVersion: sim.rom.version,
        terrainMeta: sim.terrainMeta,
        stage: sim.stage,
      });
      startLoop();
    }

    const snapshot = sim.handleCommand(cmd);
    lastEmitWallMs = performance.now();
    postMsg({ type: "SNAPSHOT", snapshot });
  } catch (err: unknown) {
    const message = err instanceof Error ? err.message : String(err);
    const stack = err instanceof Error ? err.stack : undefined;
    postMsg({ type: "ERROR", message, stack });
  }
};
