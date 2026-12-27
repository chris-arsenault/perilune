/**
 * Generic time-windowed lookup for chronologically ordered mission voice/event tapes.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

/**
 * Look up the active event in a chronologically ordered tape for a given mission time.
 * Returns the most recent event at or before `missionTimeSec` if it occurred within
 * `windowSec` seconds, or `null` if no event is currently active.
 */
export function getActiveTapeEvent<T extends { readonly missionTimeSec: number }>(
  tape: readonly T[],
  missionTimeSec: number,
  windowSec = 10
): T | null {
  let latest: T | null = null;
  for (let i = 0; i < tape.length; i++) {
    const evt = tape[i];
    if (evt.missionTimeSec <= missionTimeSec) {
      latest = evt;
    } else {
      break;
    }
  }
  if (!latest) return null;
  return missionTimeSec - latest.missionTimeSec <= windowSec ? latest : null;
}
