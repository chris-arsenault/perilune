import {
  createContext,
  useCallback,
  useContext,
  useId,
  useRef,
  type FocusEvent,
  type MouseEvent,
  type TouchEvent,
} from "react";

export type PopupCategory =
  | "MISSION"
  | "TRANSPORT"
  | "VIEWPORT"
  | "TELEMETRY"
  | "DSKY"
  | "ATTITUDE"
  | "CONTROL"
  | "PHYSICS LAB"
  | "AGC CORE"
  | "GUIDANCE"
  | "SENSOR"
  | "VEHICLE";

export type PopupTone = "cyan" | "amber" | "emerald" | "crimson" | "violet" | "muted";

export type PopupPlacement = "auto" | "top" | "bottom" | "left" | "right";

export interface PopupContent {
  category: PopupCategory;
  title: string;
  badge?: {
    label: string;
    tone?: PopupTone;
  };
  /** Static: what this readout, instrument, or control is (never changes). */
  what: string;
  /** Static: how to read values or operate this control (never changes). */
  howToRead: string;
  /** Live: exact current value or state. */
  now: string;
  /** Live: plain-English interpretation of what the current reading means right now. */
  means: string;
  /** Accent color for brackets and live NOW/MEANS emphasis. */
  tone?: PopupTone;
  /** Optional footer hint (e.g. keyboard shortcut or AUTO/MANUAL mode cue). */
  hint?: string;
}

export type PopupContentGetter = () => PopupContent | null;

export interface ExplainBindProps {
  "data-explain": "true";
  onMouseEnter: (e: MouseEvent<Element>) => void;
  onMouseLeave: () => void;
  onFocus: (e: FocusEvent<Element>) => void;
  onBlur: () => void;
  onTouchStart: (e: TouchEvent<Element>) => void;
}

export interface ObservatoryPopupContextValue {
  activate: (
    key: string,
    anchor: Element,
    getContent: PopupContentGetter,
    placement: PopupPlacement,
    immediate: boolean
  ) => void;
  deactivate: (key: string) => void;
  /** Touch equivalent of hovering: opens the popup if the finger stays put. */
  beginLongPress: (
    key: string,
    anchor: Element,
    getContent: PopupContentGetter,
    placement: PopupPlacement,
    event: globalThis.TouchEvent
  ) => void;
  dismissNow: () => void;
}

export const ObservatoryPopupContext = createContext<ObservatoryPopupContextValue | null>(null);

export type ExplainBinder = (
  id: string,
  getContent: PopupContentGetter,
  placement?: PopupPlacement
) => ExplainBindProps;

/**
 * Returns a stable binder `explain(id, () => PopupContent, placement?)` that
 * attaches custom Observatory hover/focus/long-press popups to any element with zero
 * wrapper DOM nodes and zero idle computation cost.
 */
export function useExplain(): ExplainBinder {
  const ctx = useContext(ObservatoryPopupContext);
  const scopeId = useId();
  const gettersRef = useRef<Map<string, PopupContentGetter>>(new Map());
  const ctxRef = useRef(ctx);
  ctxRef.current = ctx;

  return useCallback<ExplainBinder>(
    (id, getContent, placement = "auto") => {
      const fullKey = `${scopeId}:${id}`;
      gettersRef.current.set(fullKey, getContent);

      return {
        "data-explain": "true",
        onMouseEnter: (e: MouseEvent<Element>) => {
          ctxRef.current?.activate(
            fullKey,
            e.currentTarget,
            () => gettersRef.current.get(fullKey)?.() ?? null,
            placement,
            false
          );
        },
        onMouseLeave: () => {
          ctxRef.current?.deactivate(fullKey);
        },
        onFocus: (e: FocusEvent<Element>) => {
          let isFocusVisible = true;
          try {
            isFocusVisible = e.currentTarget.matches(":focus-visible");
          } catch {
            isFocusVisible = true;
          }
          if (!isFocusVisible) return;
          ctxRef.current?.activate(
            fullKey,
            e.currentTarget,
            () => gettersRef.current.get(fullKey)?.() ?? null,
            placement,
            true
          );
        },
        onBlur: () => {
          ctxRef.current?.deactivate(fullKey);
        },
        onTouchStart: (e: TouchEvent<Element>) => {
          ctxRef.current?.beginLongPress(
            fullKey,
            e.currentTarget,
            () => gettersRef.current.get(fullKey)?.() ?? null,
            placement,
            e.nativeEvent
          );
        },
      };
    },
    [scopeId]
  );
}
