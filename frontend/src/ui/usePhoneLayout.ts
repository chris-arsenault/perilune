import { useSyncExternalStore } from "react";

/**
 * Narrow screens, plus phones held sideways: those are wide enough to look like a small
 * desktop window but far too short for one.
 */
const PHONE_QUERY = "(max-width: 820px), ((pointer: coarse) and (max-height: 500px))";

function phoneQuery(): MediaQueryList | null {
  return typeof window.matchMedia === "function" ? window.matchMedia(PHONE_QUERY) : null;
}

function subscribe(onChange: () => void): () => void {
  const query = phoneQuery();
  query?.addEventListener("change", onChange);
  return () => query?.removeEventListener("change", onChange);
}

/** True when the page should use the one-panel-at-a-time phone layout. */
export function usePhoneLayout(): boolean {
  return useSyncExternalStore(subscribe, () => phoneQuery()?.matches ?? false);
}
