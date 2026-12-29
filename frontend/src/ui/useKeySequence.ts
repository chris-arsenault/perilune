import { useCallback, useEffect, useRef } from "react";
import type { DskyKey, SimCommand } from "../contracts";

const KEY_PACE_MS = 70;

/**
 * Types keys on the DSKY one after another. Its keyboard channel is a single register that the
 * computer reads on an interrupt, so keys sent all at once would be lost.
 */
export function useKeySequence(
  onCommand: (command: SimCommand) => void,
  resetOn?: unknown
): (keys: readonly DskyKey[]) => void {
  const timers = useRef<number[]>([]);
  const send = useRef(onCommand);
  send.current = onCommand;

  const stop = useCallback(() => {
    timers.current.forEach((id) => window.clearTimeout(id));
    timers.current = [];
  }, []);
  useEffect(() => stop, [stop, resetOn]);

  return useCallback(
    (keys) => {
      stop();
      timers.current = keys.map((key, i) =>
        window.setTimeout(() => send.current({ type: "DSKY_KEY", key }), i * KEY_PACE_MS)
      );
    },
    [stop]
  );
}
