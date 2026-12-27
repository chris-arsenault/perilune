import type { CameraState } from "../contracts";
import { computeScaleBar, formatCameraDistance, formatCameraModeCaption } from "./scaleBarMath";

export interface ScaleBarProps {
  cameraState: CameraState | null;
  viewportHeightPx: number;
}

export function ScaleBar({ cameraState, viewportHeightPx }: ScaleBarProps) {
  if (!cameraState) {
    return null;
  }

  const metrics = computeScaleBar(cameraState.distanceM, cameraState.fovDeg, viewportHeightPx);
  const barWidthPx = Math.round(metrics.widthPx);
  const halfX = Math.round(barWidthPx / 2) + 0.5;
  const showMidLabel = barWidthPx >= 96;

  return (
    <aside
      className="obs-scale-bar"
      aria-label={`Viewport scale bar ${metrics.label}`}
      data-testid="scale-bar"
    >
      <div className="obs-scale-bar-top" style={{ width: `${barWidthPx}px` }}>
        <span className="obs-scale-bar-zero">0</span>
        {showMidLabel && <span className="obs-scale-bar-mid">{metrics.halfLabel}</span>}
        <span className="obs-scale-bar-label" data-testid="scale-bar-label">
          {metrics.label}
        </span>
      </div>

      <svg
        className="obs-scale-bar-svg"
        width={barWidthPx}
        height={10}
        viewBox={`0 0 ${barWidthPx} 10`}
        aria-hidden="true"
        data-testid="scale-bar-svg"
      >
        <path
          className="obs-scale-bar-bracket"
          d={`M 0.5 1 V 8.5 H ${barWidthPx - 0.5} V 1`}
          fill="none"
        />
        <line className="obs-scale-bar-tick" x1={halfX} y1={4} x2={halfX} y2={8.5} />
      </svg>

      <div className="obs-scale-bar-caption" data-testid="scale-bar-caption">
        <span className="obs-scale-bar-mode">{formatCameraModeCaption(cameraState.mode)}</span>
        <span className="obs-scale-bar-sep" aria-hidden="true">
          ·
        </span>
        <span className="obs-scale-bar-dist">
          DIST {formatCameraDistance(cameraState.distanceM)}
        </span>
      </div>
    </aside>
  );
}
