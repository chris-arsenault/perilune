import { useEffect, useRef } from "react";
import {
  DEFAULT_GRAPHICS_SETTINGS,
  type CameraMode,
  type CameraState,
  type GraphicsSettings,
  type MapFocusTarget,
  type ObservatorySnapshot,
  type RenderOverlayFlags,
  type TerrainPatchMeta,
  type VectorRendererHandle,
} from "../contracts";
import { createVectorRenderer } from "../renderer";

/** Phones have dense screens and small GPUs: 1.75 draws about half the pixels 2.5 would. */
function maxPixelRatio(): number {
  return window.matchMedia?.("(pointer: coarse)").matches ? 1.75 : 2.5;
}

export interface ViewportCanvasProps {
  snapshot: ObservatorySnapshot | null;
  terrainMeta: TerrainPatchMeta | null;
  cameraMode: CameraMode;
  /** KSP-style 1:1 System Map focus target (`SYSTEM` | `EARTH` | `SHIP` | `MOON`). */
  mapFocus?: MapFocusTarget;
  overlays: RenderOverlayFlags;
  /** Toggleable Chimera HD rendering engine upgrades (defaults to all 8 enabled). */
  graphics?: GraphicsSettings;
  /** Desktop left dock open state (used to compute unobstructed framing safe area). */
  leftDockOpen?: boolean;
  /** Desktop right dock open state (used to compute unobstructed framing safe area). */
  rightDockOpen?: boolean;
  /** True on phone layout where panels render outside the 3D viewport instead of overlaying its sides. */
  phone?: boolean;
  rendererFactory?: (canvas: HTMLCanvasElement) => VectorRendererHandle;
  /** Optional imperative hook so App can push 60fps snapshots without React re-renders. */
  onRendererReady?: (handle: VectorRendererHandle | null) => void;
  /**
   * Optional throttled (~15 Hz) camera geometry callback for zoom-aware HUD overlays.
   * Fires only when `distanceM`, `fovDeg`, `mode`, or `viewportHeightPx` changes by > 0.5%.
   */
  onCameraChange?: (state: CameraState, viewportHeightPx: number) => void;
}

interface PointerPoint {
  x: number;
  y: number;
}

interface ReportedCameraSnapshot {
  mode: CameraMode;
  distanceM: number;
  fovDeg: number;
  viewportHeightPx: number;
}

const ORBIT_SENSITIVITY_RAD_PER_PX = 0.0055;
const WHEEL_ZOOM_SCALE = 0.0012;
const CAMERA_EMIT_MIN_MS = 66; // ~15 Hz throttle
const CAMERA_CHANGE_REL_TOL = 0.005; // 0.5% delta threshold

function hasRelativeDelta(next: number, prev: number, minAbs = 1e-4): boolean {
  return Math.abs(next - prev) > Math.max(minAbs, Math.abs(prev) * CAMERA_CHANGE_REL_TOL);
}

export function ViewportCanvas({
  snapshot,
  terrainMeta,
  cameraMode,
  mapFocus = "SYSTEM",
  overlays,
  graphics = DEFAULT_GRAPHICS_SETTINGS,
  leftDockOpen = true,
  rightDockOpen = true,
  phone = false,
  rendererFactory = createVectorRenderer,
  onRendererReady,
  onCameraChange,
}: ViewportCanvasProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const rendererRef = useRef<VectorRendererHandle | null>(null);
  const factoryRef = useRef(rendererFactory);
  factoryRef.current = rendererFactory;
  const onRendererReadyRef = useRef(onRendererReady);
  onRendererReadyRef.current = onRendererReady;
  const onCameraChangeRef = useRef(onCameraChange);
  onCameraChangeRef.current = onCameraChange;
  const checkCameraRef = useRef<((force?: boolean) => void) | null>(null);

  // Keep latest props in refs so initial mount can apply them immediately.
  const latestSnapshotRef = useRef(snapshot);
  latestSnapshotRef.current = snapshot;
  const latestTerrainRef = useRef(terrainMeta);
  latestTerrainRef.current = terrainMeta;
  const latestCameraModeRef = useRef(cameraMode);
  latestCameraModeRef.current = cameraMode;
  const latestMapFocusRef = useRef(mapFocus);
  latestMapFocusRef.current = mapFocus;
  const latestOverlaysRef = useRef(overlays);
  latestOverlaysRef.current = overlays;
  const latestGraphicsRef = useRef(graphics);
  latestGraphicsRef.current = graphics;
  const latestLayoutRef = useRef({ leftDockOpen, rightDockOpen, phone });
  latestLayoutRef.current = { leftDockOpen, rightDockOpen, phone };
  const syncSafeAreaRef = useRef<(() => void) | null>(null);

  // Mount WebGL2 renderer, ResizeObserver, pointer/wheel/touch handlers, and RAF loop.
  useEffect(() => {
    const canvas = canvasRef.current;
    const container = containerRef.current;
    if (!canvas || !container) {
      return;
    }

    const renderer = factoryRef.current(canvas);
    rendererRef.current = renderer;
    onRendererReadyRef.current?.(renderer);

    // Seed initial state onto freshly created renderer
    if (latestTerrainRef.current) {
      renderer.setTerrainMeta(latestTerrainRef.current);
    }
    renderer.setCameraMode(latestCameraModeRef.current);
    renderer.setMapFocus?.(latestMapFocusRef.current);
    renderer.setOverlays(latestOverlaysRef.current);
    renderer.setGraphicsSettings?.(latestGraphicsRef.current);
    if (latestSnapshotRef.current) {
      renderer.updateSnapshot(latestSnapshotRef.current);
    }

    let viewportHeightPx = 1;
    let lastCameraEmitMs = -Infinity;
    let lastReported: ReportedCameraSnapshot | null = null;

    const maybeEmitCameraState = (nowMs: number, force = false) => {
      const cb = onCameraChangeRef.current;
      if (!cb) {
        return;
      }
      if (!force && nowMs >= lastCameraEmitMs && nowMs - lastCameraEmitMs < CAMERA_EMIT_MIN_MS) {
        return;
      }
      const cam = renderer.getCameraState();
      const changed =
        lastReported === null ||
        cam.mode !== lastReported.mode ||
        hasRelativeDelta(cam.distanceM, lastReported.distanceM) ||
        hasRelativeDelta(cam.fovDeg, lastReported.fovDeg) ||
        hasRelativeDelta(viewportHeightPx, lastReported.viewportHeightPx, 1);

      if (changed) {
        lastCameraEmitMs = nowMs;
        lastReported = {
          mode: cam.mode,
          distanceM: cam.distanceM,
          fovDeg: cam.fovDeg,
          viewportHeightPx,
        };
        cb(cam, viewportHeightPx);
      }
    };

    checkCameraRef.current = (force = false) => {
      maybeEmitCameraState(performance.now(), force);
    };

    const syncSafeArea = (width: number, height: number) => {
      const {
        leftDockOpen: leftOpen,
        rightDockOpen: rightOpen,
        phone: isPhone,
      } = latestLayoutRef.current;
      if (isPhone) {
        renderer.setViewportSafeArea?.({
          clearWidthRatio: 1,
          clearHeightRatio: Math.max(0.45, Math.min(1, (height - 84) / Math.max(1, height))),
        });
        return;
      }
      const narrow = width <= 1380;
      const leftW = leftOpen ? (narrow ? 344 : 392) : 0;
      const rightW = rightOpen ? (narrow ? 432 : 516) : 0;
      const clearW = Math.max(
        0.22,
        Math.min(1, (width - leftW - rightW - 28) / Math.max(1, width))
      );
      const clearH = Math.max(0.45, Math.min(1, (height - 144) / Math.max(1, height)));
      renderer.setViewportSafeArea?.({ clearWidthRatio: clearW, clearHeightRatio: clearH });
    };

    const syncSize = () => {
      const rect = container.getBoundingClientRect();
      const width = Math.max(1, Math.floor(rect.width || window.innerWidth || 1));
      const height = Math.max(1, Math.floor(rect.height || window.innerHeight || 1));
      const dpr = Math.max(1, Math.min(window.devicePixelRatio || 1, maxPixelRatio()));
      viewportHeightPx = height;
      renderer.resize(width, height, dpr);
      syncSafeArea(width, height);
      maybeEmitCameraState(performance.now(), true);
    };
    syncSafeAreaRef.current = () => {
      const rect = container.getBoundingClientRect();
      const width = Math.max(1, Math.floor(rect.width || window.innerWidth || 1));
      const height = Math.max(1, Math.floor(rect.height || window.innerHeight || 1));
      syncSafeArea(width, height);
      maybeEmitCameraState(performance.now(), true);
    };
    syncSize();

    let resizeObserver: ResizeObserver | null = null;
    if (typeof ResizeObserver !== "undefined") {
      resizeObserver = new ResizeObserver(() => {
        syncSize();
      });
      resizeObserver.observe(container);
    } else {
      window.addEventListener("resize", syncSize);
    }

    // Active pointer tracking for mouse drag orbit and 2-finger pinch zoom
    const pointers = new Map<number, PointerPoint>();
    let lastPinchDist: number | null = null;

    const getPinchDistance = (): number | null => {
      if (pointers.size < 2) {
        return null;
      }
      const iter = pointers.values();
      const p1 = iter.next().value as PointerPoint;
      const p2 = iter.next().value as PointerPoint;
      return Math.hypot(p2.x - p1.x, p2.y - p1.y);
    };

    const onPointerDown = (e: PointerEvent) => {
      if (e.button !== 0 && e.pointerType === "mouse") {
        return;
      }
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      lastPinchDist = getPinchDistance();
      try {
        canvas.setPointerCapture?.(e.pointerId);
      } catch {
        // Ignore capture failure in headless DOM environments
      }
    };

    const onPointerMove = (e: PointerEvent) => {
      const prev = pointers.get(e.pointerId);
      if (!prev) {
        return;
      }
      const dx = e.clientX - prev.x;
      const dy = e.clientY - prev.y;
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });

      if (pointers.size === 1) {
        renderer.orbitCamera(-dx * ORBIT_SENSITIVITY_RAD_PER_PX, dy * ORBIT_SENSITIVITY_RAD_PER_PX);
      } else if (pointers.size >= 2) {
        const dist = getPinchDistance();
        if (dist !== null && lastPinchDist !== null && dist > 1) {
          const factor = lastPinchDist / dist;
          renderer.zoomCamera(Math.max(0.75, Math.min(1.33, factor)));
        }
        lastPinchDist = dist;
      }
    };

    const onPointerUpOrCancel = (e: PointerEvent) => {
      pointers.delete(e.pointerId);
      lastPinchDist = getPinchDistance();
      try {
        if (canvas.hasPointerCapture?.(e.pointerId)) {
          canvas.releasePointerCapture?.(e.pointerId);
        }
      } catch {
        // Ignore release failure
      }
    };

    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const clampedDelta = Math.max(-400, Math.min(400, e.deltaY));
      const factor = Math.exp(clampedDelta * WHEEL_ZOOM_SCALE);
      renderer.zoomCamera(factor);
    };

    canvas.addEventListener("pointerdown", onPointerDown);
    canvas.addEventListener("pointermove", onPointerMove);
    canvas.addEventListener("pointerup", onPointerUpOrCancel);
    canvas.addEventListener("pointercancel", onPointerUpOrCancel);
    canvas.addEventListener("lostpointercapture", onPointerUpOrCancel);
    canvas.addEventListener("wheel", onWheel, { passive: false });

    let rafId = 0;
    let active = true;
    const renderFrame = (nowMs: number) => {
      if (!active) {
        return;
      }
      renderer.render(nowMs);
      maybeEmitCameraState(nowMs);
      rafId = window.requestAnimationFrame(renderFrame);
    };
    rafId = window.requestAnimationFrame(renderFrame);

    return () => {
      active = false;
      checkCameraRef.current = null;
      window.cancelAnimationFrame(rafId);
      if (resizeObserver) {
        resizeObserver.disconnect();
      } else {
        window.removeEventListener("resize", syncSize);
      }
      canvas.removeEventListener("pointerdown", onPointerDown);
      canvas.removeEventListener("pointermove", onPointerMove);
      canvas.removeEventListener("pointerup", onPointerUpOrCancel);
      canvas.removeEventListener("pointercancel", onPointerUpOrCancel);
      canvas.removeEventListener("lostpointercapture", onPointerUpOrCancel);
      canvas.removeEventListener("wheel", onWheel);
      onRendererReadyRef.current?.(null);
      renderer.dispose();
      rendererRef.current = null;
    };
  }, []);

  useEffect(() => {
    if (rendererRef.current && snapshot) {
      rendererRef.current.updateSnapshot(snapshot);
    }
  }, [snapshot]);

  useEffect(() => {
    if (rendererRef.current && terrainMeta) {
      rendererRef.current.setTerrainMeta(terrainMeta);
    }
  }, [terrainMeta]);

  useEffect(() => {
    if (rendererRef.current) {
      rendererRef.current.setCameraMode(cameraMode);
      checkCameraRef.current?.(true);
    }
  }, [cameraMode]);

  useEffect(() => {
    if (rendererRef.current) {
      rendererRef.current.setMapFocus?.(mapFocus);
      checkCameraRef.current?.(true);
    }
  }, [mapFocus]);

  useEffect(() => {
    if (rendererRef.current) {
      rendererRef.current.setOverlays(overlays);
    }
  }, [overlays]);

  useEffect(() => {
    rendererRef.current?.setGraphicsSettings?.(graphics);
  }, [graphics]);

  useEffect(() => {
    syncSafeAreaRef.current?.();
  }, [leftDockOpen, rightDockOpen, phone]);

  return (
    <div ref={containerRef} className="obs-viewport" aria-label="3D Wireframe Observatory Viewport">
      <canvas ref={canvasRef} className="obs-viewport-canvas" />
      <div className="obs-viewport-vignette" aria-hidden="true" />
    </div>
  );
}
