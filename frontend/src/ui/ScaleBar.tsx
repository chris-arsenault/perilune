import type { CameraState, MissionStageId, ReferenceFrameDescriptor } from "../contracts";
import { useExplain } from "./observatoryPopupContext";
import { buildScaleBarPopup } from "./popupContentTopBar";
import {
  computeProjectedSurfaceSpanM,
  computeScaleBar,
  formatCameraDistance,
  formatCameraModeCaption,
  formatScaleReferencePlane,
} from "./scaleBarMath";
import { getStageUiMeta } from "./stageRegistry";

export interface ScaleBarProps {
  cameraState: CameraState | null;
  viewportHeightPx: number;
  /** Vehicle altitude above local terrain (m) for projected surface scale. */
  altitudeM?: number | null;
  /** Active mission stage ID for vehicle/surface plane labeling. */
  stageId?: MissionStageId;
  /** Active reference frame descriptor (suppresses flat-Z surface projection in BODY_INERTIAL). */
  frame?: ReferenceFrameDescriptor;
}

export function ScaleBar({
  cameraState,
  viewportHeightPx,
  altitudeM = null,
  stageId = "POWERED_DESCENT",
  frame,
}: ScaleBarProps) {
  const explain = useExplain();
  if (!cameraState) {
    return null;
  }

  const metrics = computeScaleBar(cameraState.distanceM, cameraState.fovDeg, viewportHeightPx);
  const barWidthPx = Math.round(metrics.widthPx);
  const halfX = Math.round(barWidthPx / 2) + 0.5;
  const showMidLabel = barWidthPx >= (metrics.stepMeters >= 10_000_000 ? 112 : 96);
  const refPlane = formatScaleReferencePlane(cameraState.mode, altitudeM, stageId, frame);
  const stageMeta = getStageUiMeta(stageId);
  const isCislunar = stageMeta.capabilities.hasCislunar;
  const isBodyInertial = (frame ?? stageMeta.descriptor.frame).kind === "BODY_INERTIAL";
  const surfaceSpanM =
    isCislunar || isBodyInertial || cameraState.mode === "COCKPIT_LPD"
      ? null
      : computeProjectedSurfaceSpanM(
          cameraState.positionEnuM,
          cameraState.targetEnuM,
          cameraState.distanceM,
          metrics.stepMeters,
          altitudeM
        );

  return (
    <aside
      className="obs-scale-bar"
      aria-label={`Viewport scale bar ${metrics.label} ${refPlane}`}
      data-testid="scale-bar"
      {...explain(
        "scale-bar",
        () => buildScaleBarPopup(cameraState, metrics, refPlane, surfaceSpanM, stageId),
        "top"
      )}
    >
      <div className="obs-scale-bar-plane" data-testid="scale-bar-plane">
        <span className="obs-scale-bar-plane-tag">SCALE · {refPlane}</span>
      </div>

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
        <span className="obs-scale-bar-mode">
          {formatCameraModeCaption(cameraState.mode, stageId)}
        </span>
        <span className="obs-scale-bar-sep" aria-hidden="true">
          ·
        </span>
        <span className="obs-scale-bar-dist">
          CAM {formatCameraDistance(cameraState.distanceM)}
        </span>
        {surfaceSpanM !== null && (
          <>
            <span className="obs-scale-bar-sep" aria-hidden="true">
              ·
            </span>
            <span className="obs-scale-bar-surf" data-testid="scale-bar-surf">
              SURF ≈{formatCameraDistance(surfaceSpanM)}
            </span>
          </>
        )}
      </div>
    </aside>
  );
}
