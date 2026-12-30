import { useId, useMemo, useState } from "react";
import { CM_REENTRY_SPEC, type ObservatorySnapshot } from "../../contracts";
import {
  APOLLO11_NOMINAL_BANK_DEG,
  APOLLO11_NOMINAL_SPEED_KMS,
  ENTRY_INTERFACE_ALT_KM,
  LEO_ENTRY_SPEED_KMS,
  REENTRY_LAB_BOUNDS,
  STEEP_GLOAD_LIMIT_G,
  computeReentryCorridorLab,
  extractLiveReentryLabParams,
  type ReentryTrajectoryPoint,
} from "./reentryCorridorLab";

export interface ReentryCorridorLabProps {
  snapshot: ObservatorySnapshot | null;
}

const SVG_W = 340;
const SVG_H = 224;
const EARTH_CURVE_CENTER_X = 170;
const EARTH_CURVE_CENTER_Y = 670;
const EARTH_SURFACE_RADIUS = 472;
const ALT_PX_PER_KM = 1.05; // 121.92 km -> ~128 px above curved Earth surface
const MAX_PLOT_RANGE_KM = 4600;
const RANGE_LEFT_X = 36;
const RANGE_RIGHT_X = 316;

function snapToSlider(value: number, min: number, max: number, step: number): number {
  const safe = Number.isFinite(value) ? value : min;
  const clamped = Math.min(max, Math.max(min, safe));
  const snapped = min + Math.round((clamped - min) / step) * step;
  const bounded = Math.min(max, Math.max(min, snapped));
  const decimals = step < 0.1 ? 2 : step < 1 ? 1 : 0;
  return Number(bounded.toFixed(decimals));
}

/**
 * Project `(rangeKm, altitudeKm)` onto a curved-Earth atmospheric cross-section.
 * Range spans smoothly across the curved limb; altitude rises radially above it.
 * Does NOT clamp range to the right edge so `<clipPath>` clips long skip-lobs cleanly.
 */
function projectCurvedEarth(rangeKm: number, altitudeKm: number): { x: number; y: number } {
  const frac = Math.min(2.5, Math.max(-0.08, rangeKm / MAX_PLOT_RANGE_KM));
  const xBase = RANGE_LEFT_X + frac * (RANGE_RIGHT_X - RANGE_LEFT_X);
  const dx = Math.min(
    EARTH_SURFACE_RADIUS * 0.9,
    Math.max(-EARTH_SURFACE_RADIUS * 0.9, xBase - EARTH_CURVE_CENTER_X)
  );
  const surfaceY =
    EARTH_CURVE_CENTER_Y -
    Math.sqrt(Math.max(1, EARTH_SURFACE_RADIUS * EARTH_SURFACE_RADIUS - dx * dx));
  const clampedAlt = Math.min(180, Math.max(-4, altitudeKm));
  const y = surfaceY - clampedAlt * ALT_PX_PER_KM;
  return { x: xBase, y };
}

function buildCurvedBandPath(altitudeKm: number, steps = 28): string {
  const parts: string[] = [];
  for (let i = 0; i <= steps; i++) {
    const rKm = (i / steps) * MAX_PLOT_RANGE_KM;
    const pt = projectCurvedEarth(rKm, altitudeKm);
    parts.push(`${i === 0 ? "M" : "L"} ${pt.x.toFixed(1)} ${pt.y.toFixed(1)}`);
  }
  return parts.join(" ");
}

function buildEarthFillPath(steps = 28): string {
  const top = buildCurvedBandPath(0, steps);
  const right = projectCurvedEarth(MAX_PLOT_RANGE_KM, 0);
  const left = projectCurvedEarth(0, 0);
  return `${top} L ${right.x.toFixed(1)} ${SVG_H} L ${left.x.toFixed(1)} ${SVG_H} Z`;
}

function buildTrajectorySvgPath(points: readonly ReentryTrajectoryPoint[]): string {
  if (points.length === 0) return "";
  return points
    .map((pt, idx) => {
      const p = projectCurvedEarth(pt.rangeKm, pt.altitudeKm);
      return `${idx === 0 ? "M" : "L"} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`;
    })
    .join(" ");
}

/**
 * Build disconnected `M ... L ...` SVG subpaths for each contiguous plasma blackout
 * interval so double-dip trajectories never draw a straight chord across clear sky.
 */
function buildBlackoutSvgPaths(points: readonly ReentryTrajectoryPoint[]): string {
  const subpaths: string[] = [];
  let activeSegment: ReentryTrajectoryPoint[] = [];

  const flush = () => {
    if (activeSegment.length >= 2) {
      subpaths.push(buildTrajectorySvgPath(activeSegment));
    } else if (activeSegment.length === 1) {
      const p = projectCurvedEarth(activeSegment[0].rangeKm, activeSegment[0].altitudeKm);
      subpaths.push(`M ${p.x.toFixed(1)} ${p.y.toFixed(1)} l 0.1 0`);
    }
    activeSegment = [];
  };

  for (const pt of points) {
    if (pt.inBlackout) {
      activeSegment.push(pt);
    } else {
      flush();
    }
  }
  flush();
  return subpaths.join(" ");
}

const CORRIDOR_VISUAL_SLOPE_SCALE = 0.55;

/**
 * Compute where a ray starting at `(0, ENTRY_INTERFACE_ALT_KM)` at `gammaDeg` intersects
 * either Earth's surface (`alt = 0`) or the right plot boundary (`MAX_PLOT_RANGE_KM`).
 */
function computeCorridorRayBoundary(gammaDeg: number): {
  readonly rangeKm: number;
  readonly altitudeKm: number;
  readonly hitsSurface: boolean;
} {
  const slope = Math.tan((gammaDeg * Math.PI) / 180) * CORRIDOR_VISUAL_SLOPE_SCALE;
  if (slope >= -1e-6) {
    return {
      rangeKm: MAX_PLOT_RANGE_KM,
      altitudeKm: Math.min(150, ENTRY_INTERFACE_ALT_KM + MAX_PLOT_RANGE_KM * slope),
      hitsSurface: false,
    };
  }
  const rHit = -ENTRY_INTERFACE_ALT_KM / slope;
  if (rHit <= MAX_PLOT_RANGE_KM) {
    return { rangeKm: rHit, altitudeKm: 0, hitsSurface: true };
  }
  return {
    rangeKm: MAX_PLOT_RANGE_KM,
    altitudeKm: Math.max(0, ENTRY_INTERFACE_ALT_KM + MAX_PLOT_RANGE_KM * slope),
    hitsSurface: false,
  };
}

/**
 * Build a crisp, non-degenerate wedge polygon between `upperGammaDeg` and `lowerGammaDeg`,
 * tracing the curved Earth horizon (and right plot edge when applicable) between the two rays.
 */
function buildCorridorWedgePath(upperGammaDeg: number, lowerGammaDeg: number): string {
  const eiPt = projectCurvedEarth(0, ENTRY_INTERFACE_ALT_KM);
  const upper = computeCorridorRayBoundary(upperGammaDeg);
  const lower = computeCorridorRayBoundary(lowerGammaDeg);

  const upperPt = projectCurvedEarth(upper.rangeKm, upper.altitudeKm);
  const parts: string[] = [
    `M ${eiPt.x.toFixed(1)} ${eiPt.y.toFixed(1)}`,
    `L ${upperPt.x.toFixed(1)} ${upperPt.y.toFixed(1)}`,
  ];

  if (!upper.hitsSurface && lower.hitsSurface) {
    const rightHorizonPt = projectCurvedEarth(MAX_PLOT_RANGE_KM, 0);
    parts.push(`L ${rightHorizonPt.x.toFixed(1)} ${rightHorizonPt.y.toFixed(1)}`);
  }

  if (lower.hitsSurface) {
    const rStart = upper.hitsSurface ? upper.rangeKm : MAX_PLOT_RANGE_KM;
    const rEnd = lower.rangeKm;
    const steps = 8;
    for (let i = 1; i <= steps; i++) {
      const rKm = rStart + ((rEnd - rStart) * i) / steps;
      const pt = projectCurvedEarth(rKm, 0);
      parts.push(`L ${pt.x.toFixed(1)} ${pt.y.toFixed(1)}`);
    }
  } else {
    const lowerPt = projectCurvedEarth(lower.rangeKm, lower.altitudeKm);
    parts.push(`L ${lowerPt.x.toFixed(1)} ${lowerPt.y.toFixed(1)}`);
  }

  parts.push("Z");
  return parts.join(" ");
}

function formatBankRole(bankDeg: number): string {
  if (bankDeg <= 30) return "Full Lift-Up";
  if (bankDeg >= 150) return "Full Lift-Down";
  if (bankDeg >= 75 && bankDeg <= 105) return "Crossrange";
  return bankDeg < 90 ? "Partial Lift-Up" : "Partial Lift-Down";
}

/** Interactive Apollo 11 Reentry Corridor, Sutton-Graves Heating & Lifting Bank Lab. */
export function ReentryCorridorLab({ snapshot }: ReentryCorridorLabProps) {
  const svgClipId = `${useId()}-reentry-plot-clip`;
  const [entryGammaDeg, setEntryGammaDeg] = useState<number>(CM_REENTRY_SPEC.targetEntryGammaDeg);
  const [bankAngleDeg, setBankAngleDeg] = useState<number>(APOLLO11_NOMINAL_BANK_DEG);
  const [entrySpeedKms, setEntrySpeedKms] = useState<number>(APOLLO11_NOMINAL_SPEED_KMS);
  const [syncedLabel, setSyncedLabel] = useState<string | null>(null);

  const result = useMemo(
    () =>
      computeReentryCorridorLab({
        entryGammaDeg,
        bankAngleDeg,
        entrySpeedKms,
      }),
    [entryGammaDeg, bankAngleDeg, entrySpeedKms]
  );

  const handleApolloNominal = () => {
    setEntryGammaDeg(CM_REENTRY_SPEC.targetEntryGammaDeg);
    setBankAngleDeg(APOLLO11_NOMINAL_BANK_DEG);
    setEntrySpeedKms(APOLLO11_NOMINAL_SPEED_KMS);
    setSyncedLabel(null);
  };

  const handleLeoPreset = () => {
    setEntryGammaDeg(-4.2);
    setBankAngleDeg(APOLLO11_NOMINAL_BANK_DEG);
    setEntrySpeedKms(LEO_ENTRY_SPEED_KMS);
    setSyncedLabel(null);
  };

  const handleSkipPreset = () => {
    setEntryGammaDeg(-4.5);
    setBankAngleDeg(0);
    setEntrySpeedKms(APOLLO11_NOMINAL_SPEED_KMS);
    setSyncedLabel(null);
  };

  const handleSyncLive = () => {
    const live = extractLiveReentryLabParams(snapshot);
    setEntryGammaDeg(
      snapToSlider(
        live.entryGammaDeg,
        REENTRY_LAB_BOUNDS.gammaMinDeg,
        REENTRY_LAB_BOUNDS.gammaMaxDeg,
        REENTRY_LAB_BOUNDS.gammaStepDeg
      )
    );
    setBankAngleDeg(
      snapToSlider(
        live.bankAngleDeg,
        REENTRY_LAB_BOUNDS.bankMinDeg,
        REENTRY_LAB_BOUNDS.bankMaxDeg,
        REENTRY_LAB_BOUNDS.bankStepDeg
      )
    );
    setEntrySpeedKms(
      snapToSlider(
        live.entrySpeedKms,
        REENTRY_LAB_BOUNDS.speedMinKms,
        REENTRY_LAB_BOUNDS.speedMaxKms,
        REENTRY_LAB_BOUNDS.speedStepKms
      )
    );
    setSyncedLabel(live.sourceLabel);
  };

  // Precompute SVG geometry
  const earthFillPath = useMemo(() => buildEarthFillPath(), []);
  const earthHorizonPath = useMemo(() => buildCurvedBandPath(0), []);
  const eiBoundaryPath = useMemo(() => buildCurvedBandPath(ENTRY_INTERFACE_ALT_KM), []);
  const skipWedgePath = useMemo(() => buildCorridorWedgePath(-0.5, -5.3), []);
  const nominalWedgePath = useMemo(() => buildCorridorWedgePath(-5.3, -7.7), []);
  const steepWedgePath = useMemo(() => buildCorridorWedgePath(-7.7, -12.5), []);

  const trajectoryPath = useMemo(
    () => buildTrajectorySvgPath(result.trajectory),
    [result.trajectory]
  );
  const blackoutPath = useMemo(() => buildBlackoutSvgPaths(result.trajectory), [result.trajectory]);

  const eiStartPt = projectCurvedEarth(0, ENTRY_INTERFACE_ALT_KM);
  const hornetPt = projectCurvedEarth(result.hornetTargetRangeKm, 0);
  const endTraj = result.trajectory[result.trajectory.length - 1] ?? {
    rangeKm: 0,
    altitudeKm: ENTRY_INTERFACE_ALT_KM,
  };
  const endPt = projectCurvedEarth(endTraj.rangeKm, endTraj.altitudeKm);

  const verdictTone =
    result.verdict === "NOMINAL_CAPTURE"
      ? "is-emerald"
      : result.verdict === "SKIP_OUT"
        ? "is-amber"
        : "is-crimson";

  const trajectoryStroke =
    result.verdict === "NOMINAL_CAPTURE"
      ? "#32f59a"
      : result.verdict === "SKIP_OUT"
        ? "#ff9e2c"
        : "#ff4655";

  const missText =
    result.verdict === "SKIP_OUT"
      ? "SKIPPED TO SPACE"
      : `${result.hornetMissKm >= 0 ? "+" : ""}${Math.round(result.hornetMissKm).toLocaleString("en-US")} km`;

  return (
    <div className="wb-lab-panel" data-testid="reentry-corridor-lab">
      <div className="wb-lab-intro">
        <div className="wb-lab-formula">E_k = ½v² · q̇_s = k√(ρ/R_n)·v³ · L/D = 0.30</div>
        <p className="wb-lab-caption">
          Thread Apollo 11&apos;s 2.4° atmospheric entry corridor at 121.9 km, compare lunar return
          (11.0 km/s) vs. LEO (7.8 km/s), and steer range with roll bank angle.
        </p>
      </div>

      {/* Verdict Status Header */}
      <div className="wb-window-status-row">
        <span className={`wb-status-badge ${verdictTone}`} data-testid="reentry-verdict-badge">
          {result.verdictLabel}
        </span>
        <span className="wb-mono wb-miss-readout" data-testid="reentry-hornet-miss">
          HORNET: {missText}
        </span>
      </div>

      {/* 2D Curved-Earth Atmospheric Corridor Visualizer */}
      <div className="wb-schematic-card">
        <svg
          className="wb-schematic-svg"
          viewBox={`0 0 ${SVG_W} ${SVG_H}`}
          role="img"
          aria-label="Curved Earth horizon, 121.9 km Entry Interface, 2.4 degree entry corridor wedges, lifting trajectory, and USS Hornet target"
          data-testid="reentry-corridor-svg"
        >
          <defs>
            <clipPath id={svgClipId}>
              <rect x="6" y="6" width={SVG_W - 12} height={SVG_H - 12} />
            </clipPath>
          </defs>

          {/* Shallow Skip-Out Wedge (> -5.3°) */}
          <path d={skipWedgePath} fill="rgba(255, 70, 85, 0.12)" stroke="none" />

          {/* Nominal 2.4° Entry Corridor Wedge (-5.3° to -7.7°) */}
          <path d={nominalWedgePath} fill="rgba(50, 245, 154, 0.18)" stroke="none" />

          {/* Steep >12 G Wall Wedge (< -7.7°) */}
          <path d={steepWedgePath} fill="rgba(255, 70, 85, 0.22)" stroke="none" />

          {/* 121.9 km Entry Interface Boundary Arc */}
          <path
            d={eiBoundaryPath}
            fill="none"
            stroke="rgba(56, 232, 255, 0.6)"
            strokeWidth="1.2"
            strokeDasharray="4 3"
          />
          <text x="170" y="22" textAnchor="middle" className="wb-svg-note">
            ENTRY INTERFACE · 121.9 km (400k ft)
          </text>

          {/* Corridor Wedge Labels */}
          <text x="218" y="96" fill="#ff808b" fontFamily="var(--font-mono)" fontSize="7.5">
            SKIP (&gt; -5.3°)
          </text>
          <text x="134" y="142" fill="#32f59a" fontFamily="var(--font-mono)" fontSize="7.5">
            2.4° CORRIDOR
          </text>
          <text x="48" y="158" fill="#ff808b" fontFamily="var(--font-mono)" fontSize="7.5">
            &gt;12 G WALL
          </text>

          {/* Curved Earth Body & Horizon */}
          <path d={earthFillPath} fill="#0a1f36" />
          <path d={earthHorizonPath} fill="none" stroke="#38e8ff" strokeWidth="1.8" />
          <text x="170" y="214" textAnchor="middle" className="wb-svg-earth-label">
            PACIFIC OCEAN · EARTH HORIZON
          </text>

          {/* Clipped Trajectory & Plasma Blackout Layer */}
          <g clipPath={`url(#${svgClipId})`}>
            <path
              d={trajectoryPath}
              fill="none"
              stroke={trajectoryStroke}
              strokeWidth="2.4"
              strokeLinecap="round"
              data-testid="reentry-trajectory-path"
            />

            {blackoutPath && (
              <path
                d={blackoutPath}
                fill="none"
                stroke="#ff9e2c"
                strokeWidth="4.2"
                strokeOpacity="0.65"
                strokeLinecap="round"
                data-testid="reentry-blackout-path"
              />
            )}

            {/* Trajectory End Marker (Splashdown or Skip-Out) */}
            <circle
              cx={endPt.x}
              cy={endPt.y}
              r="4.2"
              fill={trajectoryStroke}
              stroke="#05070b"
              strokeWidth="1.2"
            />
          </g>

          {/* EI Start Point */}
          <circle
            cx={eiStartPt.x}
            cy={eiStartPt.y}
            r="3.8"
            fill="#38e8ff"
            stroke="#eef4ff"
            strokeWidth="1"
          />
          <text x={eiStartPt.x + 2} y={eiStartPt.y - 7} className="wb-svg-tli-label">
            EI
          </text>

          {/* USS Hornet CV-12 Recovery Target Marker (label cleanly above beacon) */}
          <line
            x1={hornetPt.x}
            y1={hornetPt.y - 10}
            x2={hornetPt.x}
            y2={hornetPt.y}
            stroke="#32f59a"
            strokeWidth="1.6"
          />
          <polygon
            points={`${hornetPt.x},${hornetPt.y - 13} ${hornetPt.x + 7},${hornetPt.y - 9} ${hornetPt.x},${hornetPt.y - 5}`}
            fill="#32f59a"
          />
          <text x={hornetPt.x} y={hornetPt.y - 17} textAnchor="middle" className="wb-svg-arr-label">
            USS HORNET
          </text>
        </svg>

        <div className="wb-schematic-legend">
          <span>
            <i className="wb-dot wb-dot--emerald" /> Nominal Corridor &amp; Hornet
          </span>
          <span>
            <i className="wb-dot wb-dot--amber" /> Plasma Blackout (&gt;15 W/cm²)
          </span>
          <span>
            <i className="wb-dot wb-dot--muted" /> EI 121.9 km
          </span>
        </div>
      </div>

      {/* Quick Presets & Live Sync */}
      <div className="wb-preset-row">
        <button
          type="button"
          className="obs-btn wb-preset-btn wb-btn-emerald"
          onClick={handleApolloNominal}
          data-testid="reentry-preset-nominal"
        >
          Apollo 11 Nominal (-6.48° · 11.0 km/s)
        </button>
        <button
          type="button"
          className="obs-btn wb-preset-btn"
          onClick={handleLeoPreset}
          data-testid="reentry-preset-leo"
        >
          LEO Capsule (7.8 km/s)
        </button>
      </div>
      <div className="wb-action-row">
        <button
          type="button"
          className="obs-btn"
          onClick={handleSkipPreset}
          data-testid="reentry-preset-skip"
        >
          Skip-Out (-4.5°)
        </button>
        <button
          type="button"
          className="obs-btn wb-btn-cyan"
          onClick={handleSyncLive}
          data-testid="reentry-sync-live"
        >
          Sync from Live Sim
        </button>
      </div>

      {syncedLabel && (
        <div className="wb-sync-banner" data-testid="reentry-synced-banner">
          SYNCED: <strong>{syncedLabel}</strong>
        </div>
      )}

      {/* Interactive Sliders */}
      <div className="wb-slider-group">
        <label className="wb-slider-label" htmlFor="wb-reentry-gamma">
          <span className="wb-slider-head">
            <span>Entry Angle γ (Corridor: -7.7° to -5.3°)</span>
            <strong className="wb-mono">{entryGammaDeg.toFixed(2)}°</strong>
          </span>
          <input
            id="wb-reentry-gamma"
            type="range"
            min={REENTRY_LAB_BOUNDS.gammaMinDeg}
            max={REENTRY_LAB_BOUNDS.gammaMaxDeg}
            step={REENTRY_LAB_BOUNDS.gammaStepDeg}
            value={entryGammaDeg}
            onChange={(e) => {
              setEntryGammaDeg(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="reentry-slider-gamma"
          />
        </label>

        <label className="wb-slider-label" htmlFor="wb-reentry-bank">
          <span className="wb-slider-head">
            <span>Bank Angle ({formatBankRole(bankAngleDeg)})</span>
            <strong className="wb-mono">{Math.round(bankAngleDeg)}°</strong>
          </span>
          <input
            id="wb-reentry-bank"
            type="range"
            min={REENTRY_LAB_BOUNDS.bankMinDeg}
            max={REENTRY_LAB_BOUNDS.bankMaxDeg}
            step={REENTRY_LAB_BOUNDS.bankStepDeg}
            value={bankAngleDeg}
            onChange={(e) => {
              setBankAngleDeg(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="reentry-slider-bank"
          />
        </label>

        <label className="wb-slider-label" htmlFor="wb-reentry-speed">
          <span className="wb-slider-head">
            <span>Entry Speed (LEO 7.8 → Lunar 11.2 km/s)</span>
            <strong className="wb-mono">{entrySpeedKms.toFixed(2)} km/s</strong>
          </span>
          <input
            id="wb-reentry-speed"
            type="range"
            min={REENTRY_LAB_BOUNDS.speedMinKms}
            max={REENTRY_LAB_BOUNDS.speedMaxKms}
            step={REENTRY_LAB_BOUNDS.speedStepKms}
            value={entrySpeedKms}
            onChange={(e) => {
              setEntrySpeedKms(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="reentry-slider-speed"
          />
        </label>
      </div>

      {/* Diagnostic KPI Grid */}
      <div className="wb-kpi-grid">
        <div className="wb-kpi">
          <span className="wb-kpi-label">KINETIC ENERGY</span>
          <span className="wb-kpi-val is-cyan" data-testid="reentry-kpi-energy">
            {result.specificKineticEnergyMjKg.toFixed(1)} MJ/kg (
            {result.leoEnergyMultiple.toFixed(2)}× LEO)
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">PEAK G-LOAD</span>
          <span
            className={`wb-kpi-val ${
              result.peakGLoad > STEEP_GLOAD_LIMIT_G
                ? "is-crimson"
                : result.peakGLoad >= 8
                  ? "is-amber"
                  : "is-emerald"
            }`}
            data-testid="reentry-kpi-gload"
          >
            {result.peakGLoad.toFixed(1)} G
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">PEAK HEAT FLUX</span>
          <span
            className={`wb-kpi-val ${result.peakHeatFluxWcm2 >= 250 ? "is-amber" : "is-cyan"}`}
            data-testid="reentry-kpi-heatflux"
          >
            {Math.round(result.peakHeatFluxWcm2)} W/cm²
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">PEAK AVCOAT TEMP</span>
          <span
            className={`wb-kpi-val ${result.peakAvcoatTempK >= 2600 ? "is-amber" : "is-cyan"}`}
            data-testid="reentry-kpi-temp"
          >
            {Math.round(result.peakAvcoatTempK).toLocaleString("en-US")} K
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">PLASMA BLACKOUT</span>
          <span
            className={`wb-kpi-val ${result.blackoutDurationSec > 0 ? "is-amber" : "is-emerald"}`}
            data-testid="reentry-kpi-blackout"
          >
            {Math.round(result.blackoutDurationSec)} s
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">DOWNRANGE</span>
          <span className="wb-kpi-val" data-testid="reentry-kpi-range">
            {Math.round(result.downrangeKm).toLocaleString("en-US")} km
          </span>
        </div>
      </div>

      {/* Plain-English Physical Diagnosis Callout */}
      <div
        className={`wb-callout ${
          result.verdict === "NOMINAL_CAPTURE" ? "wb-callout--ok" : "wb-callout--wall"
        }`}
        role="status"
        data-testid="reentry-diagnostic"
      >
        <div className="wb-callout-title">
          {result.verdict === "NOMINAL_CAPTURE"
            ? "CORRIDOR THREADED · FREE AEROBRAKING"
            : result.verdict === "SKIP_OUT"
              ? "SHALLOW CORRIDOR BREACH · SKIP-OUT"
              : "STEEP CORRIDOR BREACH · >12 G OVERLOAD"}
        </div>
        <p className="wb-callout-body">{result.explanation}</p>
      </div>
    </div>
  );
}
