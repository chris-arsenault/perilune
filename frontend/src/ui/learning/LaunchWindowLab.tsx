import { useMemo, useState } from "react";
import { DEG_TO_RAD, type ObservatorySnapshot } from "../../contracts";
import {
  LUNAR_SOI_RADIUS_KM,
  MOON_LEAD_ANGLE_NOMINAL_DEG,
  computeLaunchWindowLab,
  extractLiveWindowStatus,
  type LiveWindowEntry,
} from "./launchWindowLab";

export interface LaunchWindowLabProps {
  snapshot: ObservatorySnapshot | null;
}

const SVG_CX = 170;
const SVG_CY = 120;
const R_EARTH = 15;
const R_EPO = 30;
const R_MOON_ORBIT = 92;
const R_SOI = 16;

function polar(cx: number, cy: number, radius: number, deg: number): { x: number; y: number } {
  const rad = deg * DEG_TO_RAD;
  return {
    x: cx + radius * Math.cos(rad),
    y: cy - radius * Math.sin(rad),
  };
}

function buildArcPath(
  cx: number,
  cy: number,
  radius: number,
  startDeg: number,
  sweepDeg: number
): string {
  const p0 = polar(cx, cy, radius, startDeg);
  const p1 = polar(cx, cy, radius, startDeg + sweepDeg);
  const largeArc = Math.abs(sweepDeg) > 180 ? 1 : 0;
  // Counter-clockwise in screen coords (Y down) corresponds to sweep-flag = 0 when sweepDeg > 0
  const sweepFlag = sweepDeg >= 0 ? 0 : 1;
  return `M ${p0.x.toFixed(1)} ${p0.y.toFixed(1)} A ${radius} ${radius} 0 ${largeArc} ${sweepFlag} ${p1.x.toFixed(1)} ${p1.y.toFixed(1)}`;
}

function windowStateTone(state: LiveWindowEntry["state"]): string {
  switch (state) {
    case "OPEN_NOW":
      return "is-emerald";
    case "UPCOMING":
      return "is-cyan";
    case "COMPLETE":
      return "is-done";
    case "PENDING":
      return "is-muted";
  }
}

/** Interactive Earth–Moon Launch & TLI Window Explorer + Live Sim Solved Windows table. */
export function LaunchWindowLab({ snapshot }: LaunchWindowLabProps) {
  const [padDelayHours, setPadDelayHours] = useState<number>(0);
  const [parkingOrbits, setParkingOrbits] = useState<number>(1.5);
  // Start aiming directly at Moon NOW (0 deg) so learner immediately sees the ~260,000 km miss
  const [tliBurnAngleDeg, setTliBurnAngleDeg] = useState<number>(0);

  const result = useMemo(
    () =>
      computeLaunchWindowLab({
        padDelayHours,
        parkingOrbits,
        tliBurnAngleDeg,
      }),
    [padDelayHours, parkingOrbits, tliBurnAngleDeg]
  );

  const liveWindows = useMemo(() => extractLiveWindowStatus(snapshot), [snapshot]);

  const optimalLeadRounded = Number(MOON_LEAD_ANGLE_NOMINAL_DEG.toFixed(1));

  const handleSnapOptimal = () => {
    setPadDelayHours(0);
    setParkingOrbits(1.5);
    setTliBurnAngleDeg(optimalLeadRounded);
  };

  const handleAimAtMoonNow = () => {
    setTliBurnAngleDeg(0);
  };

  // Schematic coordinates
  const kscTip = polar(SVG_CX, SVG_CY, R_EARTH + 9, result.kscRotationDeg);
  const moonNow = polar(SVG_CX, SVG_CY, R_MOON_ORBIT, result.moonAngleAtTliDeg);
  const moonArr = polar(SVG_CX, SVG_CY, R_MOON_ORBIT, result.moonAngleAtArrivalDeg);
  const craftArr = polar(SVG_CX, SVG_CY, R_MOON_ORBIT, result.spacecraftArrivalAngleDeg);
  const tliBurnDeg = result.spacecraftArrivalAngleDeg - 180;
  const tliPt = polar(SVG_CX, SVG_CY, R_EPO, tliBurnDeg);
  // Prograde curved transfer arc from TLI perigee around Earth to lunar distance
  const ctrlPt = polar(SVG_CX, SVG_CY, R_MOON_ORBIT * 0.8, result.spacecraftArrivalAngleDeg - 82);
  const transferPath = `M ${tliPt.x.toFixed(1)} ${tliPt.y.toFixed(1)} Q ${ctrlPt.x.toFixed(1)} ${ctrlPt.y.toFixed(1)} ${craftArr.x.toFixed(1)} ${craftArr.y.toFixed(1)}`;
  const leadArcPath = buildArcPath(
    SVG_CX,
    SVG_CY,
    R_MOON_ORBIT,
    result.moonAngleAtTliDeg,
    result.requiredLeadAngleDeg
  );
  const moonNowLabel = polar(SVG_CX, SVG_CY, R_MOON_ORBIT + 16, result.moonAngleAtTliDeg - 10);
  const moonArrLabel = polar(SVG_CX, SVG_CY, R_MOON_ORBIT + 19, result.moonAngleAtArrivalDeg + 12);

  const statusTone =
    result.outcome === "CAPTURE_NOMINAL"
      ? "is-emerald"
      : result.outcome === "CAPTURE_MARGINAL"
        ? "is-amber"
        : "is-crimson";
  const statusLabel =
    result.outcome === "CAPTURE_NOMINAL"
      ? "LUNAR SOI CAPTURE"
      : result.outcome === "CAPTURE_MARGINAL"
        ? "MARGINAL SOI CAPTURE"
        : "DEEP SPACE MISS";
  const transferStroke =
    result.outcome === "CAPTURE_NOMINAL"
      ? "#32f59a"
      : result.outcome === "CAPTURE_MARGINAL"
        ? "#ff9e2c"
        : "#ff4655";

  return (
    <div className="wb-lab-panel" data-testid="launch-window-lab">
      {/* Status Header */}
      <div className="wb-window-status-row">
        <span className={`wb-status-badge ${statusTone}`} data-testid="window-status-badge">
          {statusLabel}
        </span>
        <span className="wb-mono wb-miss-readout" data-testid="window-miss-distance">
          MISS: {Math.round(result.missDistanceKm).toLocaleString("en-US")} km
        </span>
      </div>

      {/* 2D Earth–Moon Orbital Phase Schematic */}
      <div className="wb-schematic-card">
        <svg
          className="wb-schematic-svg"
          viewBox="0 0 340 240"
          role="img"
          aria-label="Earth-Moon launch plane, parking orbit, and 3-day TLI lead-angle intercept schematic"
          data-testid="launch-window-svg"
        >
          {/* Blueprint Crosshairs */}
          <line x1="16" y1={SVG_CY} x2="324" y2={SVG_CY} className="wb-svg-axis" />
          <line x1={SVG_CX} y1="14" x2={SVG_CX} y2="226" className="wb-svg-axis" />

          {/* Moon's Orbital Plane Band (two daily crossings at 0° and 180°) */}
          <rect
            x="24"
            y={SVG_CY - 9}
            width="292"
            height="18"
            rx="4"
            className={
              result.inLaunchPlaneWindow ? "wb-svg-plane-band is-aligned" : "wb-svg-plane-band"
            }
          />
          <text x="28" y={SVG_CY - 12} className="wb-svg-note">
            LUNAR PLANE (2×/DAY)
          </text>

          {/* Moon's Orbit Path */}
          <circle cx={SVG_CX} cy={SVG_CY} r={R_MOON_ORBIT} className="wb-svg-moon-orbit" />

          {/* 3-Day Moon Travel Lead Arc */}
          <path d={leadArcPath} className="wb-svg-lead-arc" />

          {/* Earth Parking Orbit Ring */}
          <circle cx={SVG_CX} cy={SVG_CY} r={R_EPO} className="wb-svg-epo" />

          {/* 3-Day Transfer Arc from TLI to Lunar Distance */}
          <path
            d={transferPath}
            fill="none"
            stroke={transferStroke}
            strokeWidth="2.4"
            strokeDasharray="6 4"
          />

          {/* Earth */}
          <circle cx={SVG_CX} cy={SVG_CY} r={R_EARTH} className="wb-svg-earth" />
          <text x={SVG_CX} y={SVG_CY + 3.5} textAnchor="middle" className="wb-svg-earth-label">
            EARTH
          </text>

          {/* Rotating KSC Pad 39A Vector */}
          <line
            x1={SVG_CX}
            y1={SVG_CY}
            x2={kscTip.x}
            y2={kscTip.y}
            stroke={result.inLaunchPlaneWindow ? "#32f59a" : "#ff9e2c"}
            strokeWidth="2.2"
            strokeLinecap="round"
          />
          <circle
            cx={kscTip.x}
            cy={kscTip.y}
            r="3"
            fill={result.inLaunchPlaneWindow ? "#32f59a" : "#ff9e2c"}
          />

          {/* TLI Burn Point on EPO */}
          <circle cx={tliPt.x} cy={tliPt.y} r="4" fill="#ff9e2c" stroke="#eef4ff" strokeWidth="1" />
          <text
            x={tliPt.x}
            y={tliPt.y + (tliPt.y > SVG_CY ? 13 : -7)}
            textAnchor="middle"
            className="wb-svg-tli-label"
          >
            TLI
          </text>

          {/* Moon NOW Position */}
          <circle cx={moonNow.x} cy={moonNow.y} r="5.5" className="wb-svg-moon-now" />
          <text
            x={Math.min(312, Math.max(28, moonNowLabel.x))}
            y={Math.min(230, Math.max(16, moonNowLabel.y))}
            textAnchor="middle"
            className="wb-svg-muted-label"
          >
            NOW
          </text>

          {/* Lunar SOI Capture Circle around Moon IN 3 DAYS */}
          <circle
            cx={moonArr.x}
            cy={moonArr.y}
            r={R_SOI}
            className={result.capturesLunarSoi ? "wb-svg-soi is-captured" : "wb-svg-soi"}
          />
          <circle cx={moonArr.x} cy={moonArr.y} r="6.5" className="wb-svg-moon-arr" />
          <text
            x={Math.min(310, Math.max(30, moonArrLabel.x))}
            y={Math.min(230, Math.max(16, moonArrLabel.y))}
            textAnchor="middle"
            className="wb-svg-arr-label"
          >
            MOON +3d
          </text>

          {/* Spacecraft Arrival Marker */}
          <circle
            cx={craftArr.x}
            cy={craftArr.y}
            r="4.5"
            fill={transferStroke}
            stroke="#05070b"
            strokeWidth="1.2"
          />
        </svg>
        <div className="wb-schematic-legend">
          <span>
            <i className="wb-dot wb-dot--amber" /> TLI Burn (EPO)
          </span>
          <span>
            <i className="wb-dot wb-dot--muted" /> Moon Now
          </span>
          <span>
            <i className="wb-dot wb-dot--emerald" /> Moon +3d &amp; SOI (66,183 km)
          </span>
        </div>
      </div>

      {/* Quick Action Buttons */}
      <div className="wb-action-row">
        <button
          type="button"
          className="obs-btn wb-btn-emerald"
          onClick={handleSnapOptimal}
          data-testid="window-snap-optimal"
        >
          SNAP TO OPTIMAL LEAD ({optimalLeadRounded}°)
        </button>
        <button
          type="button"
          className="obs-btn"
          onClick={handleAimAtMoonNow}
          data-testid="window-aim-now"
        >
          AIM AT MOON NOW (0°)
        </button>
      </div>

      {/* Interactive Sliders */}
      <div className="wb-slider-group">
        <label className="wb-slider-label" htmlFor="wb-window-delay">
          <span className="wb-slider-head">
            <span>Pad Launch Delay (KSC Rotation)</span>
            <strong className="wb-mono">+{padDelayHours.toFixed(1)} hr</strong>
          </span>
          <input
            id="wb-window-delay"
            type="range"
            min={0}
            max={24}
            step={0.5}
            value={padDelayHours}
            onChange={(e) => setPadDelayHours(Number(e.target.value))}
            data-testid="window-slider-delay"
          />
        </label>

        <label className="wb-slider-label" htmlFor="wb-window-epo">
          <span className="wb-slider-head">
            <span>Earth Parking Orbits (EPO)</span>
            <strong className="wb-mono">
              {parkingOrbits.toFixed(1)} orb ({Math.round(result.epoDurationMin)} min)
            </strong>
          </span>
          <input
            id="wb-window-epo"
            type="range"
            min={0.5}
            max={4.0}
            step={0.1}
            value={parkingOrbits}
            onChange={(e) => setParkingOrbits(Number(e.target.value))}
            data-testid="window-slider-epo"
          />
        </label>

        <label className="wb-slider-label" htmlFor="wb-window-lead">
          <span className="wb-slider-head">
            <span>TLI Burn Lead Angle</span>
            <strong className="wb-mono">
              {tliBurnAngleDeg >= 0
                ? `+${tliBurnAngleDeg.toFixed(1)}°`
                : `${tliBurnAngleDeg.toFixed(1)}°`}
            </strong>
          </span>
          <input
            id="wb-window-lead"
            type="range"
            min={-180}
            max={180}
            step={0.5}
            value={tliBurnAngleDeg}
            onChange={(e) => setTliBurnAngleDeg(Number(e.target.value))}
            data-testid="window-slider-lead"
          />
        </label>
      </div>

      {/* Diagnostic Metrics */}
      <div className="wb-kpi-grid">
        <div className="wb-kpi">
          <span className="wb-kpi-label">REQUIRED LEAD</span>
          <span className="wb-kpi-val is-cyan">{result.requiredLeadAngleDeg.toFixed(1)}°</span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">LUNAR SOI RADIUS</span>
          <span className="wb-kpi-val">
            {Math.round(LUNAR_SOI_RADIUS_KM).toLocaleString("en-US")} km
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">PLANE PENALTY</span>
          <span className={`wb-kpi-val ${result.inLaunchPlaneWindow ? "is-emerald" : "is-amber"}`}>
            +{Math.round(result.planeChangePenaltyMps)} m/s
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">LANDING SUN</span>
          <span className={`wb-kpi-val ${result.inSunLightingWindow ? "is-emerald" : "is-amber"}`}>
            {result.tranquilitySunElevationDeg.toFixed(1)}°
          </span>
        </div>
      </div>

      {/* Plain-English Diagnostic Callout */}
      <div
        className={`wb-callout ${result.capturesLunarSoi ? "wb-callout--ok" : "wb-callout--wall"}`}
        role="status"
        data-testid="window-diagnostic"
      >
        <p className="wb-callout-body">{result.explanation}</p>
      </div>

      {/* Live Sim Solved Windows Table */}
      <div className="wb-live-windows" data-testid="live-windows-table">
        <div className="wb-section-head">
          <span>LIVE SIM SOLVED WINDOWS</span>
          <span className="wb-mono">GET {liveWindows.missionGetLabel}</span>
        </div>
        <div className="wb-window-list">
          {liveWindows.windows.map((entry) => (
            <div key={entry.id} className="wb-window-row" data-testid={`live-window-${entry.id}`}>
              <div className="wb-window-row-main">
                <strong className="wb-window-row-title">{entry.label}</strong>
                <span className="wb-window-row-detail">{entry.detail}</span>
              </div>
              <span className={`wb-window-pill ${windowStateTone(entry.state)}`}>
                {entry.countdownLabel}
              </span>
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}
