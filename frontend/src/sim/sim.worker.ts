/**
 * Placeholder simulation Web Worker entry point replaced in Phase 4.
 * Exists on `main` so Phase 6 UI builds can statically bundle the worker URL
 * cleanly while Phases 4 and 6 execute in parallel branches.
 */
import type { SimCommand, WorkerToUiMessage } from "../contracts";

self.onmessage = (_event: MessageEvent<SimCommand>) => {
  const msg: WorkerToUiMessage = {
    type: "ERROR",
    message: "Simulation worker not yet wired (Phase 4 pending).",
  };
  self.postMessage(msg);
};
