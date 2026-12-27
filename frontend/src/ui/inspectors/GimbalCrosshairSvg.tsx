import { safeFinite } from "../format";
import type { ExplainBindProps } from "../observatoryPopupContext";

export interface GimbalCrosshairSvgProps {
  title: string;
  ariaLabel: string;
  /** Horizontal deflection angle in degrees (`+X` right). */
  xDeg: number;
  /** Vertical deflection angle in degrees (`+Y` up). */
  yDeg: number;
  /** Full-scale maximum gimbal angle in degrees. */
  maxDeg: number;
  /** Optional commanded horizontal deflection in degrees (renders cyan target box). */
  cmdXDeg?: number;
  /** Optional commanded vertical deflection in degrees (renders cyan target box). */
  cmdYDeg?: number;
  /** Draw circular gimbal limit ring inside the 56x56 square. */
  showRadiusCircle?: boolean;
  /** Draw vector line from origin to actual gimbal point. */
  showVectorLine?: boolean;
  footerText: string;
  testId?: string;
  explainProps?: ExplainBindProps;
}

const CENTER = 36;
const HALF_SPAN = 26;

function clampUnit(value: number): number {
  return Math.max(-1, Math.min(1, value));
}

export function GimbalCrosshairSvg({
  title,
  ariaLabel,
  xDeg,
  yDeg,
  maxDeg,
  cmdXDeg,
  cmdYDeg,
  showRadiusCircle = false,
  showVectorLine = false,
  footerText,
  testId,
  explainProps,
}: GimbalCrosshairSvgProps) {
  const safeMax = Math.max(0.1, Math.abs(safeFinite(maxDeg, 6)));
  const actX = CENTER + clampUnit(safeFinite(xDeg, 0) / safeMax) * HALF_SPAN;
  const actY = CENTER - clampUnit(safeFinite(yDeg, 0) / safeMax) * HALF_SPAN;
  const hasCmd = cmdXDeg !== undefined && cmdYDeg !== undefined;
  const cmdX = hasCmd ? CENTER + clampUnit(safeFinite(cmdXDeg, 0) / safeMax) * HALF_SPAN : CENTER;
  const cmdY = hasCmd ? CENTER - clampUnit(safeFinite(cmdYDeg, 0) / safeMax) * HALF_SPAN : CENTER;

  return (
    <div className="obs-reticle-box" data-testid={testId} {...explainProps}>
      <span className="obs-micro-label">{title}</span>
      <svg viewBox="0 0 72 72" className="obs-mini-svg" role="img" aria-label={ariaLabel}>
        <rect x="8" y="8" width="56" height="56" fill="#04070d" stroke="#1e2d45" strokeWidth="1" />
        {showRadiusCircle && (
          <circle
            cx={CENTER}
            cy={CENTER}
            r={HALF_SPAN}
            fill="none"
            stroke="#1a263b"
            strokeWidth="0.7"
          />
        )}
        <line x1="8" y1={CENTER} x2="64" y2={CENTER} stroke="#1e2d45" strokeWidth="0.7" />
        <line x1={CENTER} y1="8" x2={CENTER} y2="64" stroke="#1e2d45" strokeWidth="0.7" />
        {showVectorLine && (
          <line
            x1={CENTER}
            y1={CENTER}
            x2={actX.toFixed(1)}
            y2={actY.toFixed(1)}
            stroke="#a78bfa"
            strokeWidth="1.2"
          />
        )}
        {hasCmd && (
          <rect
            x={(cmdX - 3.5).toFixed(1)}
            y={(cmdY - 3.5).toFixed(1)}
            width="7"
            height="7"
            fill="none"
            stroke="#38e8ff"
            strokeWidth="1"
          />
        )}
        <circle cx={actX.toFixed(1)} cy={actY.toFixed(1)} r={hasCmd ? "2.8" : "3"} fill="#ff9e2c" />
      </svg>
      <span className="obs-mono-tiny">{footerText}</span>
    </div>
  );
}
