/**
 * Dedicated Simulation Web Worker running `MissionSimulation` (opcode-level Block II
 * `AgcCpu` executing `LUMINARY-099-PERILUNE` + 6-DOF `LmPhysicsEngine`) off the UI thread.
 */

import type { SimCommand, WorkerToUiMessage } from "../contracts";
import { MissionSimulation } from "./missionSimulation";

const TICK_INTERVAL_MS = 16; // ~60 Hz simulation & telemetry cadence
const MAX_WALL_DT_SEC = 0.05; // Cap wall-clock dt to prevent spiral of death on tab wake

let sim: MissionSimulation | null = null;
let loopTimer: ReturnType<typeof setInterval> | null = null;
let lastTickWallMs = 0;

function postMsg(msg: WorkerToUiMessage): void {
  self.postMessage(msg);
}

function emitSnapshot(): void {
  if (!sim) return;
  postMsg({
    type: "SNAPSHOT",
    snapshot: sim.getSnapshot(),
  });
}

function stopLoop(): void {
  if (loopTimer !== null) {
    clearInterval(loopTimer);
    loopTimer = null;
  }
}

function startLoop(): void {
  if (loopTimer !== null) return;
  lastTickWallMs = performance.now();
  loopTimer = setInterval(() => {
    if (!sim || sim.isPaused()) {
      lastTickWallMs = performance.now();
      return;
    }
    const now = performance.now();
    const rawDt = Math.min(MAX_WALL_DT_SEC, Math.max(0, (now - lastTickWallMs) / 1000));
    lastTickWallMs = now;
    if (rawDt <= 0) return;

    try {
      const scaledDt = rawDt * sim.getTimeScale();
      const snapshot = sim.step(scaledDt);
      postMsg({ type: "SNAPSHOT", snapshot });
    } catch (err: unknown) {
      stopLoop();
      const message = err instanceof Error ? err.message : String(err);
      const stack = err instanceof Error ? err.stack : undefined;
      postMsg({ type: "ERROR", message, stack });
    }
  }, TICK_INTERVAL_MS);
}

self.onmessage = (event: MessageEvent<SimCommand>): void => {
  const cmd = event.data;
  try {
    if (cmd.type === "INIT") {
      stopLoop();
      sim = new MissionSimulation(cmd.preset ?? "PDI_FULL", cmd.perturbations);
      postMsg({
        type: "READY",
        romName: sim.rom.name,
        romVersion: sim.rom.version,
        terrainMeta: sim.terrainMeta,
      });
      emitSnapshot();
      startLoop();
      return;
    }

    if (!sim) {
      sim = new MissionSimulation("PDI_FULL");
      postMsg({
        type: "READY",
        romName: sim.rom.name,
        romVersion: sim.rom.version,
        terrainMeta: sim.terrainMeta,
      });
      startLoop();
    }

    const snapshot = sim.handleCommand(cmd);
    postMsg({ type: "SNAPSHOT", snapshot });
  } catch (err: unknown) {
    const message = err instanceof Error ? err.message : String(err);
    const stack = err instanceof Error ? err.stack : undefined;
    postMsg({ type: "ERROR", message, stack });
  }
};
