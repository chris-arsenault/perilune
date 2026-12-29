import { useMemo, useState } from "react";
import { DEG_TO_RAD, RAD_TO_DEG, type ObservatorySnapshot } from "../../contracts";
import {
  COELLIPTIC_NOMINAL_DELTA_H_KM,
  DELTA_H_MAX_KM,
  DELTA_H_MIN_KM,
  DELTA_H_STEP_KM,
  PHASE_MAX_DEG,
  PHASE_MIN_DEG,
  PHASE_STEP_DEG,
  TPI_TARGET_ELEVATION_DEG,
  computeRendezvousPhasingLab,
  computeTpiPhaseAngleDeg,
  extractLiveRendezvousParams,
  snapToSlider,
} from "./rendezvousPhasingLab";

export interface RendezvousPhasingLabProps {
  snapshot: ObservatorySnapshot | null;
}

const SVG_W = 340;
const SVG_H = 240;
const SVG_CX = 170;
const SVG_CY = 360;
const R_MOON = 216;
const R_CSM = 324;
const EAGLE_ORBIT_ANGLE_DEG = 104;

function polar(cx: number, cy: number, radius: number, deg: number): { x: number; y: number } {
  const rad = deg * DEG_TO_RAD;
  return {
    x: cx + radius * Math.cos(rad),
    y: cy - radius * Math.sin(rad),
  };
}

function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}

/**
 * Compute visual angular offset (deg) along the zoomed lunar-limb schematic so that
 * `0°` phase sits straight overhead, `tpiPhaseAngleDeg` aligns dead-on the drawn `26.6°`
 * target elevation ray, and large trailing phases dip visibly below Eagle's local horizon.
 */
function computeVisualPhaseDeg(
  csmPhaseAheadDeg: number,
  tpiPhaseAngleDeg: number,
  rEagleVis: number
): number {
  const elRad = TPI_TARGET_ELEVATION_DEG * DEG_TO_RAD;
  const visTpiPhiDeg = Math.max(
    4,
    (Math.acos(clamp((rEagleVis / R_CSM) * Math.cos(elRad), -1, 1)) - elRad) * RAD_TO_DEG
  );

  // Constrain visual phase so `csmAngleDeg = EAGLE_ORBIT_ANGLE_DEG - visPhaseDeg` stays strictly
  // inside `[64°, 116°]` across all `(Δh, phase)` inputs, keeping Columbia well inside viewBox.
  const maxPosVisPhase = 40;
  const maxNegVisPhase = 12;

  if (csmPhaseAheadDeg === 0) {
    return 0;
  }
  if (csmPhaseAheadDeg > 0 && csmPhaseAheadDeg <= tpiPhaseAngleDeg) {
    return clamp(
      (csmPhaseAheadDeg / Math.max(0.05, tpiPhaseAngleDeg)) * visTpiPhiDeg,
      0,
      maxPosVisPhase
    );
  }
  if (csmPhaseAheadDeg > tpiPhaseAngleDeg) {
    const excess = csmPhaseAheadDeg - tpiPhaseAngleDeg;
    const maxExcess = Math.max(1, PHASE_MAX_DEG - tpiPhaseAngleDeg);
    const extraSpan = Math.max(4, maxPosVisPhase - visTpiPhiDeg);
    return clamp(
      visTpiPhiDeg + Math.sqrt(clamp(excess / maxExcess, 0, 1)) * extraSpan,
      0,
      maxPosVisPhase
    );
  }
  // Behind Eagle (negative phase)
  const negFrac = clamp(Math.abs(csmPhaseAheadDeg) / Math.abs(PHASE_MIN_DEG), 0, 1);
  return -(Math.sqrt(negFrac) * maxNegVisPhase);
}

/** Interactive Coelliptic Rendezvous, Orbital Phasing & 26.6° TPI Intercept Mini-Lab. */
export function RendezvousPhasingLab({ snapshot }: RendezvousPhasingLabProps) {
  const nominalTpiPhase = useMemo(
    () =>
      snapToSlider(
        computeTpiPhaseAngleDeg(COELLIPTIC_NOMINAL_DELTA_H_KM),
        PHASE_MIN_DEG,
        PHASE_MAX_DEG,
        PHASE_STEP_DEG
      ),
    []
  );

  // Start trailing slightly behind TPI (+8.0°) so learner sees catch-up and can slide or snap to 26.6°
  const [deltaAltKm, setDeltaAltKm] = useState<number>(COELLIPTIC_NOMINAL_DELTA_H_KM);
  const [csmPhaseAheadDeg, setCsmPhaseAheadDeg] = useState<number>(8.0);
  const [syncedLabel, setSyncedLabel] = useState<string | null>(null);

  const result = useMemo(
    () =>
      computeRendezvousPhasingLab({
        deltaAltKm,
        csmPhaseAheadDeg,
      }),
    [deltaAltKm, csmPhaseAheadDeg]
  );

  const handleSnapApollo11Tpi = () => {
    setDeltaAltKm(COELLIPTIC_NOMINAL_DELTA_H_KM);
    setCsmPhaseAheadDeg(nominalTpiPhase);
    setSyncedLabel(null);
  };

  const handleTrailingFar = () => {
    setDeltaAltKm(COELLIPTIC_NOMINAL_DELTA_H_KM);
    setCsmPhaseAheadDeg(30.0);
    setSyncedLabel(null);
  };

  const handleSyncLive = () => {
    const live = extractLiveRendezvousParams(snapshot);
    setDeltaAltKm(live.deltaAltKm);
    setCsmPhaseAheadDeg(live.csmPhaseAheadDeg);
    setSyncedLabel(live.sourceLabel);
  };

  // Schematic geometry (zoomed concentric lunar limb)
  const visDeltaH =
    14 + ((result.deltaAltKm - DELTA_H_MIN_KM) / (DELTA_H_MAX_KM - DELTA_H_MIN_KM)) * 62;
  const rEagleVis = R_CSM - visDeltaH;
  const visPhaseDeg = computeVisualPhaseDeg(
    result.csmPhaseAheadDeg,
    result.tpiPhaseAngleDeg,
    rEagleVis
  );

  const eaglePt = polar(SVG_CX, SVG_CY, rEagleVis, EAGLE_ORBIT_ANGLE_DEG);
  const csmAngleDeg = clamp(EAGLE_ORBIT_ANGLE_DEG - visPhaseDeg, 64, 116);
  const csmPt = polar(SVG_CX, SVG_CY, R_CSM, csmAngleDeg);

  // Local horizontal tangent direction at Eagle (pointing forward/rightward along orbit)
  const localHorizDeg = EAGLE_ORBIT_ANGLE_DEG - 90; // +14 deg in standard polar coords
  const horizStart = polar(eaglePt.x, eaglePt.y, 44, localHorizDeg + 180);
  const horizEnd = polar(eaglePt.x, eaglePt.y, 138, localHorizDeg);

  // 26.6° TPI optical target ray from Eagle, capped so tip & label always stay strictly inside viewBox
  const tpiRayAngleDeg = localHorizDeg + TPI_TARGET_ELEVATION_DEG;
  const tpiRayRad = tpiRayAngleDeg * DEG_TO_RAD;
  const maxTpiRayLenY = Math.max(24, (eaglePt.y - 16) / Math.max(0.05, Math.sin(tpiRayRad)));
  const maxTpiRayLenX = Math.max(24, (286 - eaglePt.x) / Math.max(0.05, Math.cos(tpiRayRad)));
  const tpiRayLen = Math.min(126, maxTpiRayLenY, maxTpiRayLenX);
  const tpiRayEnd = polar(eaglePt.x, eaglePt.y, tpiRayLen, tpiRayAngleDeg);
  const tpiTickPt = polar(eaglePt.x, eaglePt.y, Math.min(58, tpiRayLen * 0.55), tpiRayAngleDeg);

  // Live LOS elevation arc from local horizontal up to LOS line (when Columbia is ahead & above horizontal)
  const losVecX = csmPt.x - eaglePt.x;
  const losVecY = eaglePt.y - csmPt.y; // flip Y for standard math angle
  const losScreenAngleDeg = Math.atan2(losVecY, losVecX) * RAD_TO_DEG;
  const drawnElevDeg = losScreenAngleDeg - localHorizDeg;
  const showElevArc = result.csmPhaseAheadDeg > 0 && drawnElevDeg > 1 && drawnElevDeg < 88;
  const elevArcRadius = 46;
  const arcStartPt = polar(eaglePt.x, eaglePt.y, elevArcRadius, localHorizDeg);
  const arcEndPt = polar(eaglePt.x, eaglePt.y, elevArcRadius, losScreenAngleDeg);
  const elevArcPath = `M ${arcStartPt.x.toFixed(1)} ${arcStartPt.y.toFixed(1)} A ${elevArcRadius} ${elevArcRadius} 0 0 0 ${arcEndPt.x.toFixed(1)} ${arcEndPt.y.toFixed(1)}`;

  // Curved 130° intercept transfer arc (only drawn while Columbia is at or ahead of Eagle; clamped inside viewBox)
  const showForwardIntercept = result.csmPhaseAheadDeg >= 0;
  const interceptTargetDeg = clamp(csmAngleDeg - 14, 63, 94);
  const interceptEnd = polar(SVG_CX, SVG_CY, R_CSM, interceptTargetDeg);
  const interceptCtrl = polar(
    SVG_CX,
    SVG_CY,
    (rEagleVis + R_CSM) * 0.5 + 8,
    (EAGLE_ORBIT_ANGLE_DEG + interceptTargetDeg) * 0.5
  );
  const transferArcPath = `M ${eaglePt.x.toFixed(1)} ${eaglePt.y.toFixed(1)} Q ${interceptCtrl.x.toFixed(1)} ${interceptCtrl.y.toFixed(1)} ${interceptEnd.x.toFixed(1)} ${interceptEnd.y.toFixed(1)}`;

  const statusTone =
    result.tpiStatus === "OPEN"
      ? "is-emerald"
      : result.tpiStatus === "APPROACHING"
        ? "is-amber"
        : "is-crimson";
  const statusLabel =
    result.tpiStatus === "OPEN"
      ? "26.6° TPI WINDOW OPEN"
      : result.tpiStatus === "APPROACHING"
        ? "COELLIPTIC CATCH-UP"
        : "TPI WINDOW PASSED";
  const losStroke =
    result.tpiStatus === "OPEN"
      ? "#32f59a"
      : result.tpiStatus === "APPROACHING"
        ? "#ff9e2c"
        : "#ff4655";

  const timeToTpiDisplay =
    result.tpiStatus === "OPEN"
      ? "OPEN NOW"
      : result.timeToTpiMin === null
        ? "PASSED"
        : `${result.timeToTpiMin.toFixed(1)} min`;

  return (
    <div className="wb-lab-panel" data-testid="rendezvous-phasing-lab">
      {/* Status Header */}
      <div className="wb-window-status-row">
        <span className={`wb-status-badge ${statusTone}`} data-testid="phasing-status-badge">
          {statusLabel}
        </span>
        <span className="wb-mono wb-miss-readout" data-testid="phasing-elevation-readout">
          LOS EL: {result.losElevationDeg.toFixed(1)}° (26.6° TPI)
        </span>
      </div>

      {/* 2D Concentric Lunar Orbit & 26.6° LOS Visualizer */}
      <div className="wb-schematic-card">
        <svg
          className="wb-schematic-svg"
          viewBox={`0 0 ${SVG_W} ${SVG_H}`}
          role="img"
          aria-label="Concentric lunar orbit visualizer showing Columbia at 110 km, Eagle lower coelliptic orbit, 26.6 degree TPI sightline, and intercept transfer arc"
          data-testid="rendezvous-phasing-svg"
        >
          {/* Moon Limb */}
          <circle
            cx={SVG_CX}
            cy={SVG_CY}
            r={R_MOON}
            fill="#121b2b"
            stroke="#3a4f70"
            strokeWidth="1.6"
          />
          <text x={SVG_CX} y={SVG_H - 18} textAnchor="middle" className="wb-svg-muted-label">
            LUNAR SURFACE · R = 1,737 km (RETROGRADE ORBIT →)
          </text>

          {/* Columbia 110 km Target Orbit (Dashed Violet) */}
          <circle
            cx={SVG_CX}
            cy={SVG_CY}
            r={R_CSM}
            fill="none"
            stroke="#a78bfa"
            strokeWidth="1.6"
            strokeDasharray="6 4"
          />
          <text x="16" y="30" className="wb-svg-note">
            CSM-107 · 110 km
          </text>

          {/* Eagle Lower Coelliptic Orbit (Cyan) */}
          <circle
            cx={SVG_CX}
            cy={SVG_CY}
            r={rEagleVis}
            fill="none"
            stroke="#38e8ff"
            strokeWidth="1.6"
          />
          <text x="16" y="42" className="wb-svg-note">
            LM-5 · {result.eagleAltKm.toFixed(1)} km (Δh {result.deltaAltKm.toFixed(1)} km)
          </text>

          {/* Eagle Local Horizontal Tangent Line */}
          <line
            x1={horizStart.x}
            y1={horizStart.y}
            x2={horizEnd.x}
            y2={horizEnd.y}
            stroke="#647b9c"
            strokeWidth="1.1"
            strokeDasharray="3 3"
          />

          {/* 26.6° Target TPI Reference Ray & Tick */}
          <line
            x1={eaglePt.x}
            y1={eaglePt.y}
            x2={tpiRayEnd.x}
            y2={tpiRayEnd.y}
            stroke="rgba(50, 245, 154, 0.45)"
            strokeWidth="1.2"
            strokeDasharray="4 4"
          />
          <circle cx={tpiTickPt.x} cy={tpiTickPt.y} r="2.2" fill="#32f59a" />
          <text
            x={Math.min(312, tpiRayEnd.x + 4)}
            y={Math.max(14, tpiRayEnd.y + 3)}
            className="wb-svg-arr-label"
          >
            26.6° TPI
          </text>

          {/* Curved 130° Transfer Intercept Arc */}
          {showForwardIntercept && (
            <>
              <path
                d={transferArcPath}
                fill="none"
                stroke={result.tpiWindowOpen ? "#32f59a" : "rgba(56, 232, 255, 0.55)"}
                strokeWidth={result.tpiWindowOpen ? "2.4" : "1.5"}
                strokeDasharray="5 4"
              />
              <circle
                cx={interceptEnd.x}
                cy={interceptEnd.y}
                r="3"
                fill="none"
                stroke={result.tpiWindowOpen ? "#32f59a" : "#38e8ff"}
                strokeWidth="1.2"
              />
            </>
          )}

          {/* Live Elevation Angle Arc */}
          {showElevArc && <path d={elevArcPath} fill="none" stroke={losStroke} strokeWidth="2" />}

          {/* Live LOS Vector from Eagle to Columbia */}
          <line
            x1={eaglePt.x}
            y1={eaglePt.y}
            x2={csmPt.x}
            y2={csmPt.y}
            stroke={losStroke}
            strokeWidth="2.1"
          />

          {/* LM-5 Eagle Marker */}
          <circle
            cx={eaglePt.x}
            cy={eaglePt.y}
            r="5"
            fill="#38e8ff"
            stroke="#05070b"
            strokeWidth="1.4"
          />
          <text
            x={eaglePt.x - 10}
            y={eaglePt.y + 16}
            textAnchor="middle"
            className="wb-svg-tli-label"
          >
            EAGLE
          </text>

          {/* CSM-107 Columbia Marker */}
          <circle
            cx={csmPt.x}
            cy={csmPt.y}
            r="5.5"
            fill="#a78bfa"
            stroke="#eef4ff"
            strokeWidth="1.3"
          />
          <text
            x={clamp(csmPt.x, 36, 304)}
            y={Math.max(16, csmPt.y - 10)}
            textAnchor="middle"
            className="wb-svg-arr-label"
          >
            COLUMBIA
          </text>
        </svg>

        <div className="wb-schematic-legend">
          <span>
            <i className="wb-dot" style={{ background: "#38e8ff" }} /> Eagle (
            {result.eagleAltKm.toFixed(1)} km)
          </span>
          <span>
            <i className="wb-dot" style={{ background: "#a78bfa" }} /> Columbia (110 km)
          </span>
          <span>
            <i className="wb-dot wb-dot--emerald" /> 26.6° TPI &amp; 130° Arc
          </span>
        </div>
      </div>

      {/* Quick Action Buttons */}
      <div className="wb-action-row">
        <button
          type="button"
          className="obs-btn wb-btn-emerald"
          onClick={handleSnapApollo11Tpi}
          data-testid="phasing-snap-tpi"
        >
          SNAP APOLLO 11 TPI (27.8 km · 26.6°)
        </button>
        <button
          type="button"
          className="obs-btn"
          onClick={handleTrailingFar}
          data-testid="phasing-trailing-far"
        >
          TRAILING FAR BEHIND (+30°)
        </button>
        <button
          type="button"
          className="obs-btn wb-btn-cyan"
          onClick={handleSyncLive}
          data-testid="phasing-sync-live"
        >
          SYNC FROM LIVE SIM
        </button>
      </div>

      {syncedLabel && (
        <div className="wb-sync-banner" data-testid="phasing-synced-banner">
          SYNCED: <strong>{syncedLabel}</strong>
        </div>
      )}

      {/* Interactive Sliders */}
      <div className="wb-slider-group">
        <label className="wb-slider-label" htmlFor="wb-phasing-deltah">
          <span className="wb-slider-head">
            <span>Coelliptic Altitude Separation (Δh)</span>
            <strong className="wb-mono">
              {deltaAltKm.toFixed(1)} km (LM at {result.eagleAltKm.toFixed(1)} km)
            </strong>
          </span>
          <input
            id="wb-phasing-deltah"
            type="range"
            min={DELTA_H_MIN_KM}
            max={DELTA_H_MAX_KM}
            step={DELTA_H_STEP_KM}
            value={deltaAltKm}
            onChange={(e) => {
              setDeltaAltKm(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="phasing-slider-deltah"
          />
        </label>

        <label className="wb-slider-label" htmlFor="wb-phasing-angle">
          <span className="wb-slider-head">
            <span>CSM Phase Ahead of Eagle</span>
            <strong className="wb-mono">
              {csmPhaseAheadDeg >= 0
                ? `+${csmPhaseAheadDeg.toFixed(1)}°`
                : `${csmPhaseAheadDeg.toFixed(1)}°`}
            </strong>
          </span>
          <input
            id="wb-phasing-angle"
            type="range"
            min={PHASE_MIN_DEG}
            max={PHASE_MAX_DEG}
            step={PHASE_STEP_DEG}
            value={csmPhaseAheadDeg}
            onChange={(e) => {
              setCsmPhaseAheadDeg(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="phasing-slider-phase"
          />
        </label>
      </div>

      {/* Diagnostic Keplerian & Rendezvous KPIs */}
      <div className="wb-kpi-grid">
        <div className="wb-kpi">
          <span className="wb-kpi-label">COLUMBIA (110 km)</span>
          <span className="wb-kpi-val">
            {result.csmSpeedMps.toFixed(0)} m/s · {result.csmPeriodMin.toFixed(1)}m
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">EAGLE ({result.eagleAltKm.toFixed(1)} km)</span>
          <span className="wb-kpi-val is-cyan">
            {result.eagleSpeedMps.toFixed(0)} m/s · {result.eaglePeriodMin.toFixed(1)}m
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">CATCH-UP RATE</span>
          <span className="wb-kpi-val is-emerald">
            {result.catchUpRateDegPerMin.toFixed(3)}°/m ({result.catchUpDegPerOrbit.toFixed(1)}
            °/orb)
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">CLOSING SPEED</span>
          <span className="wb-kpi-val is-cyan">{result.closingSpeedMps.toFixed(1)} m/s</span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">TIME TO 26.6° TPI</span>
          <span
            className={`wb-kpi-val ${result.tpiWindowOpen ? "is-emerald" : result.tpiStatus === "PASSED" ? "is-crimson" : "is-amber"}`}
            data-testid="phasing-time-to-tpi"
          >
            {timeToTpiDisplay}
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">130° LAMBERT Δv</span>
          <span className="wb-kpi-val">
            {result.transferDeltaVMps.toFixed(1)} m/s ({result.tpiBurnDeltaVMps.toFixed(1)}+
            {result.tpfBurnDeltaVMps.toFixed(1)})
          </span>
        </div>
      </div>

      {/* Plain-English Diagnostic Callout */}
      <div
        className={`wb-callout ${result.tpiWindowOpen ? "wb-callout--ok" : result.tpiStatus === "PASSED" ? "wb-callout--wall" : ""}`}
        role="status"
        data-testid="phasing-diagnostic"
      >
        <p className="wb-callout-body">{result.explanation}</p>
      </div>
    </div>
  );
}
