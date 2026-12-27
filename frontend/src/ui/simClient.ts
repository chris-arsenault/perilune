import type { SimCommand, WorkerToUiMessage } from "../contracts";

/** Listener callback receiving typed messages from the simulation Web Worker. */
export type SimClientListener = (message: WorkerToUiMessage) => void;

/**
 * Typed transport abstraction between the React observatory HUD and the
 * simulation Web Worker. Injectable in tests for deterministic headless verification.
 */
export interface SimClient {
  send(command: SimCommand): void;
  subscribe(listener: SimClientListener): () => void;
  dispose(): void;
}

/**
 * Create a production `SimClient` backed by the dedicated module Web Worker
 * (`../sim/sim.worker.ts`). Gracefully surfaces startup or runtime worker errors
 * without crashing the observatory shell.
 */
export function createWorkerSimClient(): SimClient {
  const listeners = new Set<SimClientListener>();
  let disposed = false;
  let worker: Worker | null = null;
  let startupError: WorkerToUiMessage | null = null;

  const emit = (msg: WorkerToUiMessage): void => {
    if (disposed) {
      return;
    }
    for (const listener of listeners) {
      listener(msg);
    }
  };

  try {
    worker = new Worker(new URL("../sim/sim.worker.ts", import.meta.url), {
      type: "module",
    });

    worker.onmessage = (event: MessageEvent<WorkerToUiMessage>) => {
      emit(event.data);
    };

    worker.onerror = (event: ErrorEvent) => {
      const errorMsg: WorkerToUiMessage = {
        type: "ERROR",
        message: event.message || "Simulation worker encountered an unhandled error.",
        stack: event.filename
          ? `${event.filename}:${event.lineno ?? 0}:${event.colno ?? 0}`
          : undefined,
      };
      emit(errorMsg);
    };

    worker.onmessageerror = () => {
      emit({
        type: "ERROR",
        message: "Simulation worker message deserialization error.",
      });
    };
  } catch (err) {
    const message =
      err instanceof Error ? err.message : "Failed to initialize simulation Web Worker.";
    startupError = {
      type: "ERROR",
      message,
      stack: err instanceof Error ? err.stack : undefined,
    };
  }

  return {
    send(command: SimCommand): void {
      if (disposed || !worker) {
        return;
      }
      try {
        worker.postMessage(command);
      } catch (err) {
        emit({
          type: "ERROR",
          message: err instanceof Error ? err.message : "Failed to post command to sim worker.",
        });
      }
    },

    subscribe(listener: SimClientListener): () => void {
      if (disposed) {
        return () => {};
      }
      listeners.add(listener);
      if (startupError) {
        listener(startupError);
      }
      return () => {
        listeners.delete(listener);
      };
    },

    dispose(): void {
      if (disposed) {
        return;
      }
      disposed = true;
      listeners.clear();
      if (worker) {
        worker.terminate();
        worker = null;
      }
    },
  };
}
