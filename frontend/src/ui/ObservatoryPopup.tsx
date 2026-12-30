import {
  useCallback,
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
  type ReactNode,
} from "react";
import { createPortal } from "react-dom";
import {
  ObservatoryPopupContext,
  type ObservatoryPopupContextValue,
  type PopupContentGetter,
  type PopupPlacement,
  type PopupTone,
} from "./observatoryPopupContext";

interface ActivePopupTarget {
  key: string;
  anchor: Element;
  getContent: PopupContentGetter;
  placement: PopupPlacement;
}

const OPEN_DELAY_MS = 170;
const CLOSE_GRACE_MS = 95;
const WARM_WINDOW_MS = 280;
const LONG_PRESS_MS = 450;
const LONG_PRESS_SLOP_PX = 10;
const VIEWPORT_MARGIN_PX = 10;
const ANCHOR_GAP_PX = 10;

interface ComputedCoords {
  left: number;
  top?: number;
  bottom?: number;
  side: "top" | "bottom" | "left" | "right";
}

function computePopupCoords(
  anchorRect: DOMRect,
  popupWidth: number,
  popupHeight: number,
  preferred: PopupPlacement,
  vw: number,
  vh: number
): ComputedCoords {
  const spaceAbove = anchorRect.top - VIEWPORT_MARGIN_PX;
  const spaceBelow = vh - anchorRect.bottom - VIEWPORT_MARGIN_PX;
  const spaceLeft = anchorRect.left - VIEWPORT_MARGIN_PX;
  const spaceRight = vw - anchorRect.right - VIEWPORT_MARGIN_PX;

  const fitsSide = (side: "top" | "bottom" | "left" | "right"): boolean => {
    if (side === "top") return spaceAbove >= popupHeight + ANCHOR_GAP_PX;
    if (side === "bottom") return spaceBelow >= popupHeight + ANCHOR_GAP_PX;
    if (side === "left") return spaceLeft >= popupWidth + ANCHOR_GAP_PX;
    return spaceRight >= popupWidth + ANCHOR_GAP_PX;
  };

  let order: ("top" | "bottom" | "left" | "right")[];
  if (preferred === "right") {
    order = ["right", "left", "bottom", "top"];
  } else if (preferred === "left") {
    order = ["left", "right", "bottom", "top"];
  } else if (preferred === "bottom") {
    order = ["bottom", "top", "right", "left"];
  } else if (preferred === "top") {
    order = ["top", "bottom", "right", "left"];
  } else {
    const cx = anchorRect.left + anchorRect.width / 2;
    const cy = anchorRect.top + anchorRect.height / 2;
    if (cy < 120) {
      order = ["bottom", "right", "left", "top"];
    } else if (cy > vh - 120) {
      order = ["top", "right", "left", "bottom"];
    } else if (cx < vw * 0.36) {
      order = ["right", "bottom", "top", "left"];
    } else if (cx > vw * 0.64) {
      order = ["left", "bottom", "top", "right"];
    } else {
      order = ["bottom", "top", "right", "left"];
    }
  }

  let side = order.find(fitsSide);
  if (!side) {
    const scores: Record<"top" | "bottom" | "left" | "right", number> = {
      top: spaceAbove / Math.max(1, popupHeight),
      bottom: spaceBelow / Math.max(1, popupHeight),
      left: spaceLeft / Math.max(1, popupWidth),
      right: spaceRight / Math.max(1, popupWidth),
    };
    side = order.reduce((best, cand) => (scores[cand] > scores[best] ? cand : best), order[0]);
  }

  let left = 0;
  if (side === "bottom" || side === "top") {
    left = anchorRect.left + anchorRect.width / 2 - popupWidth / 2;
  } else if (side === "right") {
    left = anchorRect.right + ANCHOR_GAP_PX;
  } else {
    left = anchorRect.left - popupWidth - ANCHOR_GAP_PX;
  }

  const maxLeft = Math.max(VIEWPORT_MARGIN_PX, vw - popupWidth - VIEWPORT_MARGIN_PX);
  left = Math.round(Math.max(VIEWPORT_MARGIN_PX, Math.min(maxLeft, left)));

  if (side === "top") {
    // Anchor by bottom edge so minor live text updates never shift the popup vertically
    const desiredBottom = vh - (anchorRect.top - ANCHOR_GAP_PX);
    const maxBottom = Math.max(VIEWPORT_MARGIN_PX, vh - popupHeight - VIEWPORT_MARGIN_PX);
    const bottom = Math.round(Math.max(VIEWPORT_MARGIN_PX, Math.min(maxBottom, desiredBottom)));
    return { left, bottom, side };
  }

  // Anchor by top edge so live telemetry updates never re-center/jitter the popup
  let top =
    side === "bottom"
      ? anchorRect.bottom + ANCHOR_GAP_PX
      : anchorRect.top + anchorRect.height / 2 - popupHeight / 2;
  const maxTop = Math.max(VIEWPORT_MARGIN_PX, vh - popupHeight - VIEWPORT_MARGIN_PX);
  top = Math.round(Math.max(VIEWPORT_MARGIN_PX, Math.min(maxTop, top)));

  return { left, top, side };
}

interface PopupViewportProps {
  target: ActivePopupTarget | null;
  liveRevision: unknown;
  onDismiss: () => void;
}

function PopupViewport({ target, liveRevision, onDismiss }: PopupViewportProps) {
  const popupRef = useRef<HTMLDivElement | null>(null);
  const [coords, setCoords] = useState<ComputedCoords | null>(null);

  void liveRevision;
  const isConnected = target ? target.anchor.isConnected : false;
  const content = target && isConnected ? target.getContent() : null;

  useEffect(() => {
    if (target && !isConnected) {
      onDismiss();
    }
  }, [target, isConnected, onDismiss]);

  const hasContent = content !== null;
  const targetKey = target?.key ?? null;

  // Lock popup coordinates once per hovered target — NEVER re-compute on live telemetry ticks
  // so flickering indicators like COMP ACTY never cause the popup to jump up/down.
  useLayoutEffect(() => {
    if (!target || !hasContent || !target.anchor.isConnected) {
      setCoords((prev) => (prev === null ? prev : null));
      return;
    }
    const el = popupRef.current;
    if (!el) return;

    const style = window.getComputedStyle(target.anchor);
    if (style.display === "none" || style.visibility === "hidden") {
      onDismiss();
      return;
    }

    const anchorRect = target.anchor.getBoundingClientRect();
    const popupRect = el.getBoundingClientRect();
    const width = popupRect.width > 0 ? popupRect.width : 396;
    const height = popupRect.height > 0 ? popupRect.height : 220;
    const vw = window.innerWidth || 1280;
    const vh = window.innerHeight || 800;

    const next = computePopupCoords(anchorRect, width, height, target.placement, vw, vh);
    setCoords((prev) =>
      prev &&
      prev.left === next.left &&
      prev.top === next.top &&
      prev.bottom === next.bottom &&
      prev.side === next.side
        ? prev
        : next
    );
  }, [target, targetKey, hasContent, onDismiss]);

  if (!target || !content) {
    return null;
  }

  const tone: PopupTone = content.tone ?? content.badge?.tone ?? "cyan";
  const badgeTone: PopupTone = content.badge?.tone ?? tone;

  const posStyle = coords
    ? coords.bottom !== undefined
      ? { left: `${coords.left}px`, bottom: `${coords.bottom}px` }
      : { left: `${coords.left}px`, top: `${coords.top ?? VIEWPORT_MARGIN_PX}px` }
    : { left: "-9999px", top: "-9999px" };

  const node = (
    <div
      ref={popupRef}
      role="tooltip"
      className={`obs-popup obs-popup--${tone} ${coords ? `is-positioned obs-popup--side-${coords.side}` : "is-measuring"}`}
      style={posStyle}
      data-testid="observatory-popup"
      data-popup-key={target.key}
    >
      <div className="obs-popup-head">
        <div className="obs-popup-head-main">
          <span className="obs-popup-cat">{content.category}</span>
          <span className="obs-popup-title perilune-heading">{content.title}</span>
        </div>
        {content.badge && (
          <span className={`obs-popup-badge obs-popup-badge--${badgeTone}`}>
            {content.badge.label}
          </span>
        )}
      </div>

      <div className="obs-popup-body">
        <div className="obs-popup-section">
          <span className="obs-popup-label">WHAT</span>
          <p className="obs-popup-text">{content.what}</p>
        </div>

        <div className="obs-popup-section">
          <span className="obs-popup-label">READ</span>
          <p className="obs-popup-text">{content.howToRead}</p>
        </div>

        <div className={`obs-popup-live obs-popup-live--${tone}`}>
          <div className="obs-popup-live-row">
            <span className="obs-popup-label">NOW</span>
            <span className="obs-popup-now" data-testid="observatory-popup-now">
              {content.now}
            </span>
          </div>
          <div className="obs-popup-live-row obs-popup-live-row--means">
            <span className="obs-popup-label">MEANS</span>
            <p className="obs-popup-means" data-testid="observatory-popup-means">
              {content.means}
            </p>
          </div>
        </div>
      </div>

      {content.hint && <div className="obs-popup-hint">{content.hint}</div>}
    </div>
  );

  return typeof document !== "undefined" ? createPortal(node, document.body) : node;
}

export interface ObservatoryPopupProviderProps {
  /** Pass snapshot or changing value so the single open popup stays live while hovered. */
  liveRevision?: unknown;
  /** Override hover open delay in ms (defaults to 170ms; useful in tests). */
  openDelayMs?: number;
  children: ReactNode;
}

export function ObservatoryPopupProvider({
  liveRevision,
  openDelayMs = OPEN_DELAY_MS,
  children,
}: ObservatoryPopupProviderProps) {
  const [active, setActive] = useState<ActivePopupTarget | null>(null);
  const activeKeyRef = useRef<string | null>(null);
  const openTimerRef = useRef<number | null>(null);
  const closeTimerRef = useRef<number | null>(null);
  const lastClosedAtRef = useRef<number>(0);
  const activeAnchorRef = useRef<Element | null>(null);
  const touchingRef = useRef(false);
  const longPressTimerRef = useRef<number | null>(null);
  const longPressEventRef = useRef<TouchEvent | null>(null);
  const longPressOpenedRef = useRef(false);

  const clearTimers = useCallback(() => {
    if (openTimerRef.current !== null) {
      window.clearTimeout(openTimerRef.current);
      openTimerRef.current = null;
    }
    if (closeTimerRef.current !== null) {
      window.clearTimeout(closeTimerRef.current);
      closeTimerRef.current = null;
    }
  }, []);

  const dismissNow = useCallback(() => {
    clearTimers();
    if (activeKeyRef.current !== null) {
      activeKeyRef.current = null;
      lastClosedAtRef.current = performance.now();
      setActive(null);
    }
  }, [clearTimers]);

  const activate = useCallback(
    (
      key: string,
      anchor: Element,
      getContent: PopupContentGetter,
      placement: PopupPlacement,
      immediate: boolean
    ) => {
      // Browsers fake a hover after every tap; on touch only a long press explains
      if (touchingRef.current && !immediate) return;
      clearTimers();
      const now = performance.now();
      const isWarm =
        activeKeyRef.current !== null || now - lastClosedAtRef.current <= WARM_WINDOW_MS;
      const delay = immediate || isWarm || openDelayMs <= 0 ? 0 : openDelayMs;

      const commit = () => {
        if (!anchor.isConnected) {
          return;
        }
        activeKeyRef.current = key;
        activeAnchorRef.current = anchor;
        setActive({ key, anchor, getContent, placement });
      };

      if (delay === 0) {
        commit();
      } else {
        openTimerRef.current = window.setTimeout(() => {
          openTimerRef.current = null;
          commit();
        }, delay);
      }
    },
    [clearTimers, openDelayMs]
  );

  const deactivate = useCallback((key: string) => {
    if (openTimerRef.current !== null) {
      window.clearTimeout(openTimerRef.current);
      openTimerRef.current = null;
    }
    if (activeKeyRef.current !== key) {
      return;
    }
    if (closeTimerRef.current !== null) {
      window.clearTimeout(closeTimerRef.current);
    }
    closeTimerRef.current = window.setTimeout(() => {
      closeTimerRef.current = null;
      if (activeKeyRef.current === key) {
        activeKeyRef.current = null;
        lastClosedAtRef.current = performance.now();
        setActive(null);
      }
    }, CLOSE_GRACE_MS);
  }, []);

  const cancelLongPress = useCallback(() => {
    if (longPressTimerRef.current !== null) {
      window.clearTimeout(longPressTimerRef.current);
      longPressTimerRef.current = null;
    }
  }, []);

  const beginLongPress = useCallback<ObservatoryPopupContextValue["beginLongPress"]>(
    (key, anchor, getContent, placement, event) => {
      // The event bubbles from the innermost explained element outward: the first one wins
      if (longPressEventRef.current === event) return;
      longPressEventRef.current = event;
      cancelLongPress();
      const held = event.target instanceof Element && event.target.closest("[data-hold-control]");
      if (event.touches.length !== 1 || held) return;
      longPressTimerRef.current = window.setTimeout(() => {
        longPressTimerRef.current = null;
        longPressOpenedRef.current = true;
        activate(key, anchor, getContent, placement, true);
      }, LONG_PRESS_MS);
    },
    [activate, cancelLongPress]
  );

  useEffect(() => {
    let startX = 0;
    let startY = 0;
    const onPointerOver = (e: PointerEvent) => {
      touchingRef.current = e.pointerType === "touch";
    };
    const onTouchStart = (e: TouchEvent) => {
      longPressOpenedRef.current = false;
      startX = e.touches[0]?.clientX ?? 0;
      startY = e.touches[0]?.clientY ?? 0;
    };
    const onTouchMove = (e: TouchEvent) => {
      const t = e.touches[0];
      if (!t || Math.hypot(t.clientX - startX, t.clientY - startY) > LONG_PRESS_SLOP_PX) {
        cancelLongPress();
      }
    };
    // Lifting the finger after a long press must not also press the button under it
    const swallowAfterLongPress = (e: Event) => {
      if (!longPressOpenedRef.current) return;
      e.preventDefault();
      e.stopPropagation();
    };
    const onContextMenu = (e: Event) => {
      if (touchingRef.current) e.preventDefault();
    };

    window.addEventListener("pointerover", onPointerOver, true);
    window.addEventListener("touchstart", onTouchStart, { capture: true, passive: true });
    window.addEventListener("touchmove", onTouchMove, { capture: true, passive: true });
    window.addEventListener("touchend", cancelLongPress, true);
    window.addEventListener("touchcancel", cancelLongPress, true);
    window.addEventListener("click", swallowAfterLongPress, true);
    window.addEventListener("contextmenu", onContextMenu, true);
    return () => {
      cancelLongPress();
      window.removeEventListener("pointerover", onPointerOver, true);
      window.removeEventListener("touchstart", onTouchStart, true);
      window.removeEventListener("touchmove", onTouchMove, true);
      window.removeEventListener("touchend", cancelLongPress, true);
      window.removeEventListener("touchcancel", cancelLongPress, true);
      window.removeEventListener("click", swallowAfterLongPress, true);
      window.removeEventListener("contextmenu", onContextMenu, true);
    };
  }, [cancelLongPress]);

  useEffect(() => {
    const onPointerDown = () => {
      // A long press is over once anything else is pressed, by finger or mouse
      longPressOpenedRef.current = false;
      dismissNow();
    };
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === "Escape") {
        dismissNow();
      }
    };
    // The opcode trace scrolls itself; only scrolling that moves the anchor matters
    const onScroll = (e: Event) => {
      if (e.target instanceof Node && e.target.contains(activeAnchorRef.current)) {
        dismissNow();
      }
    };

    window.addEventListener("pointerdown", onPointerDown, true);
    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("scroll", onScroll, true);
    window.addEventListener("blur", onPointerDown);

    return () => {
      clearTimers();
      window.removeEventListener("pointerdown", onPointerDown, true);
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("scroll", onScroll, true);
      window.removeEventListener("blur", onPointerDown);
    };
  }, [clearTimers, dismissNow]);

  const contextValue = useMemo<ObservatoryPopupContextValue>(
    () => ({ activate, deactivate, beginLongPress, dismissNow }),
    [activate, deactivate, beginLongPress, dismissNow]
  );

  return (
    <ObservatoryPopupContext.Provider value={contextValue}>
      {children}
      <PopupViewport target={active} liveRevision={liveRevision} onDismiss={dismissNow} />
    </ObservatoryPopupContext.Provider>
  );
}
