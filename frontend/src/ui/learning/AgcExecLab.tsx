import { useId, useMemo, useState } from "react";
import type { ObservatorySnapshot } from "../../contracts";
import { formatSigned, safeFinite } from "../format";
import {
  AGC_CORE_SETS_MAX,
  AGC_EXEC_PRESET_1202,
  AGC_EXEC_PRESET_NOMINAL_P63,
  AGC_EXEC_SLIDER_BOUNDS,
  AGC_VAC_SLOTS_MAX,
  DAP_DEFAULT_K1_SEC,
  DAP_DEFAULT_K2_SEC2_PER_DEG,
  DAP_PHASE_SLIDER_BOUNDS,
  DAP_TIGHT_DEADBAND_DEG,
  DAP_WIDE_DEADBAND_DEG,
  evaluateAgcExecLoad,
  evaluateDapPhasePlane,
  extractLiveAgcLabParams,
  type DapCurvePoint,
} from "./agcExecLab";

export interface AgcExecLabProps {
  snapshot: ObservatorySnapshot | null;
}

type AgcLabSection = "EXEC" | "DAP";

const SVG_W = 340;
const SVG_H = 220;
const SVG_PAD_X = 34;
const SVG_PAD_Y = 22;
const PLOT_W = SVG_W - SVG_PAD_X * 2;
const PLOT_H = SVG_H - SVG_PAD_Y * 2;
const E_MAX_DEG = DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.max;
const RATE_MAX_DPS = DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.max;

function snapToSlider(value: number, min: number, max: number, step: number): number {
  const safe = Number.isFinite(value) ? value : min;
  const clamped = Math.min(max, Math.max(min, safe));
  const snapped = min + Math.round((clamped - min) / step) * step;
  const bounded = Math.min(max, Math.max(min, snapped));
  return Number(bounded.toFixed(step < 1 ? 1 : 0));
}

function toPlotXRaw(angleErrorDeg: number): number {
  const safe = Math.min(100, Math.max(-100, safeFinite(angleErrorDeg, 0)));
  return SVG_PAD_X + ((safe + E_MAX_DEG) / (2 * E_MAX_DEG)) * PLOT_W;
}

function toPlotYRaw(rateErrorDegPerSec: number): number {
  const safe = Math.min(40, Math.max(-40, safeFinite(rateErrorDegPerSec, 0)));
  return SVG_PAD_Y + (1 - (safe + RATE_MAX_DPS) / (2 * RATE_MAX_DPS)) * PLOT_H;
}

function toPlotX(angleErrorDeg: number): number {
  const clamped = Math.min(E_MAX_DEG, Math.max(-E_MAX_DEG, safeFinite(angleErrorDeg, 0)));
  return SVG_PAD_X + ((clamped + E_MAX_DEG) / (2 * E_MAX_DEG)) * PLOT_W;
}

function toPlotY(rateErrorDegPerSec: number): number {
  const clamped = Math.min(
    RATE_MAX_DPS,
    Math.max(-RATE_MAX_DPS, safeFinite(rateErrorDegPerSec, 0))
  );
  return SVG_PAD_Y + (1 - (clamped + RATE_MAX_DPS) / (2 * RATE_MAX_DPS)) * PLOT_H;
}

function curveToSvgPath(points: readonly DapCurvePoint[]): string {
  return points
    .map(
      (pt, idx) =>
        `${idx === 0 ? "M" : "L"} ${toPlotXRaw(pt.angleErrorDeg).toFixed(1)} ${toPlotYRaw(pt.rateErrorDegPerSec).toFixed(1)}`
    )
    .join(" ");
}

function buildDeadbandCorridorPolygon(
  lower: readonly DapCurvePoint[],
  upper: readonly DapCurvePoint[]
): string {
  const forward = lower.map(
    (pt) =>
      `${toPlotXRaw(pt.angleErrorDeg).toFixed(1)},${toPlotYRaw(pt.rateErrorDegPerSec).toFixed(1)}`
  );
  const backward = [...upper]
    .reverse()
    .map(
      (pt) =>
        `${toPlotXRaw(pt.angleErrorDeg).toFixed(1)},${toPlotYRaw(pt.rateErrorDegPerSec).toFixed(1)}`
    );
  return [...forward, ...backward].join(" ");
}

/**
 * Interactive Module 02 Mini-Lab:
 * - Executive & 1202/1201 Overload / BAILOUT Restart Simulator
 * - Interactive 2D DAP Phase-Plane Switching-Curve Mini-Plot
 */
export function AgcExecLab({ snapshot }: AgcExecLabProps) {
  const clipId = `wb-dap-plot-clip-${useId()}`;
  const [section, setSection] = useState<AgcLabSection>("EXEC");

  // Executive & 1202 Overload Simulator state (start on Apollo 11 1202 preset for instant insight)
  const [rrSlewStealPct, setRrSlewStealPct] = useState<number>(AGC_EXEC_PRESET_1202.rrSlewStealPct);
  const [guidanceRadarPct, setGuidanceRadarPct] = useState<number>(
    AGC_EXEC_PRESET_1202.guidanceRadarPct
  );
  const [backgroundDisplayPct, setBackgroundDisplayPct] = useState<number>(
    AGC_EXEC_PRESET_1202.backgroundDisplayPct
  );
  const [syncedExecLabel, setSyncedExecLabel] = useState<string | null>(null);

  // Interactive DAP Phase-Plane state
  const [wideDeadband, setWideDeadband] = useState<boolean>(false);
  const [angleErrorDeg, setAngleErrorDeg] = useState<number>(1.4);
  const [rateErrorDegPerSec, setRateErrorDegPerSec] = useState<number>(-0.8);
  const [syncedDapLabel, setSyncedDapLabel] = useState<string | null>(null);

  const execResult = useMemo(
    () =>
      evaluateAgcExecLoad({
        rrSlewStealPct,
        guidanceRadarPct,
        backgroundDisplayPct,
      }),
    [rrSlewStealPct, guidanceRadarPct, backgroundDisplayPct]
  );

  const liveSwitchK1 = snapshot?.dap.pitch.switchLinearSec ?? DAP_DEFAULT_K1_SEC;
  const liveSwitchK2 = snapshot?.dap.pitch.switchQuadSec2PerDeg ?? DAP_DEFAULT_K2_SEC2_PER_DEG;

  const dapResult = useMemo(
    () =>
      evaluateDapPhasePlane({
        angleErrorDeg,
        rateErrorDegPerSec,
        wideDeadband,
        switchLinearSec: liveSwitchK1,
        switchQuadSec2PerDeg: liveSwitchK2,
      }),
    [angleErrorDeg, rateErrorDegPerSec, wideDeadband, liveSwitchK1, liveSwitchK2]
  );

  const handlePreset1202 = () => {
    setRrSlewStealPct(AGC_EXEC_PRESET_1202.rrSlewStealPct);
    setGuidanceRadarPct(AGC_EXEC_PRESET_1202.guidanceRadarPct);
    setBackgroundDisplayPct(AGC_EXEC_PRESET_1202.backgroundDisplayPct);
    setSyncedExecLabel(null);
  };

  const handlePresetNominal = () => {
    setRrSlewStealPct(AGC_EXEC_PRESET_NOMINAL_P63.rrSlewStealPct);
    setGuidanceRadarPct(AGC_EXEC_PRESET_NOMINAL_P63.guidanceRadarPct);
    setBackgroundDisplayPct(AGC_EXEC_PRESET_NOMINAL_P63.backgroundDisplayPct);
    setSyncedExecLabel(null);
  };

  const handleSyncLiveAgc = () => {
    const live = extractLiveAgcLabParams(snapshot);
    setRrSlewStealPct(
      snapToSlider(
        live.exec.rrSlewStealPct,
        AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.min,
        AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.max,
        AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.step
      )
    );
    setGuidanceRadarPct(
      snapToSlider(
        live.exec.guidanceRadarPct,
        AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.min,
        AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.max,
        AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.step
      )
    );
    setBackgroundDisplayPct(
      snapToSlider(
        live.exec.backgroundDisplayPct,
        AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.min,
        AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.max,
        AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.step
      )
    );
    setSyncedExecLabel(live.sourceLabel);

    setAngleErrorDeg(
      snapToSlider(
        live.dap.angleErrorDeg,
        DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.min,
        DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.max,
        DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.step
      )
    );
    setRateErrorDegPerSec(
      snapToSlider(
        live.dap.rateErrorDegPerSec,
        DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.min,
        DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.max,
        DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.step
      )
    );
    setWideDeadband(live.dap.wideDeadband);
    setSyncedDapLabel(live.sourceLabel);
  };

  const alarmToneClass =
    execResult.alarmCode !== "NONE"
      ? "is-crimson"
      : execResult.warningHighLoad
        ? "is-amber"
        : "is-emerald";

  const dapVerdictTone =
    dapResult.firing === 0 ? "is-emerald" : dapResult.firing > 0 ? "is-amber" : "is-crimson";

  const dapDotColor =
    dapResult.firing === 0 ? "#32f59a" : dapResult.firing > 0 ? "#ff9e2c" : "#ff4655";

  const livePitchPoint = snapshot
    ? {
        x: toPlotX(snapshot.dap.pitch.current.angleErrorDeg),
        y: toPlotY(snapshot.dap.pitch.current.rateErrorDegPerSec),
      }
    : null;

  const cpuBarWidthPct = Math.min(100, Math.max(0, execResult.totalLoadPct));
  const coreBarWidthPct = Math.min(100, (execResult.coreSetsUsed / execResult.coreSetsMax) * 100);
  const vacBarWidthPct = Math.min(100, (execResult.vacUsed / execResult.vacMax) * 100);

  return (
    <div className="wb-lab-panel" data-testid="agc-exec-lab">
      {/* Sub-Section Switcher */}
      <div className="wb-seg-row" role="tablist" aria-label="AGC Mini-Lab Mode">
        <button
          type="button"
          role="tab"
          aria-selected={section === "EXEC"}
          className={`obs-btn wb-seg-btn ${section === "EXEC" ? "is-active" : ""}`}
          onClick={() => setSection("EXEC")}
          data-testid="agc-lab-tab-exec"
        >
          1202 EXECUTIVE SIM
        </button>
        <button
          type="button"
          role="tab"
          aria-selected={section === "DAP"}
          className={`obs-btn wb-seg-btn ${section === "DAP" ? "is-active" : ""}`}
          onClick={() => setSection("DAP")}
          data-testid="agc-lab-tab-dap"
        >
          DAP PHASE PLANE
        </button>
      </div>

      {section === "EXEC" ? (
        <>
          <div className="wb-lab-intro">
            <div className="wb-lab-formula">
              {AGC_CORE_SETS_MAX} Core Sets → 1202 · {AGC_VAC_SLOTS_MAX} VACs → 1201 · BAILOUT ~10
              ms
            </div>
            <p className="wb-lab-caption">
              Inject Rendezvous Radar cycle-stealing pulses on top of P63/P64 descent guidance to
              see why Alarm 1202 triggered — and why priority BAILOUT let Eagle keep landing.
            </p>
          </div>

          {/* Quick Scenario Presets */}
          <div className="wb-action-row">
            <button
              type="button"
              className="obs-btn"
              onClick={handlePreset1202}
              data-testid="agc-preset-1202"
            >
              APOLLO 11 1202 (RR IN SLEW)
            </button>
            <button
              type="button"
              className="obs-btn wb-btn-emerald"
              onClick={handlePresetNominal}
              data-testid="agc-preset-nominal"
            >
              NOMINAL P63 DESCENT
            </button>
          </div>

          <div className="wb-action-row">
            <button
              type="button"
              className="obs-btn wb-btn-cyan"
              onClick={handleSyncLiveAgc}
              data-testid="agc-sync-live"
            >
              SYNC FROM LIVE AGC
            </button>
          </div>

          {syncedExecLabel && (
            <div className="wb-sync-banner" data-testid="agc-synced-banner">
              SYNCED LIVE AGC: <strong>{syncedExecLabel}</strong>
            </div>
          )}

          {/* Status Badge Row */}
          <div className="wb-window-status-row">
            <span className={`wb-status-badge ${alarmToneClass}`} data-testid="agc-alarm-badge">
              {execResult.alarmLabel}
            </span>
            <span className="wb-mono wb-miss-readout" data-testid="agc-total-load">
              CPU: {execResult.totalLoadPct}%
            </span>
          </div>

          {/* Load Sliders */}
          <div className="wb-slider-group">
            <label className="wb-slider-label" htmlFor="wb-agc-rr">
              <span className="wb-slider-head">
                <span>Rendezvous Radar Cycle-Stealing</span>
                <strong className="wb-mono">{rrSlewStealPct}%</strong>
              </span>
              <input
                id="wb-agc-rr"
                type="range"
                min={AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.min}
                max={AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.max}
                step={AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.step}
                value={rrSlewStealPct}
                onChange={(e) => {
                  setRrSlewStealPct(Number(e.target.value));
                  setSyncedExecLabel(null);
                }}
                data-testid="agc-slider-rr"
              />
            </label>

            <label className="wb-slider-label" htmlFor="wb-agc-guidance">
              <span className="wb-slider-head">
                <span>Guidance / Landing Radar Load</span>
                <strong className="wb-mono">{guidanceRadarPct}%</strong>
              </span>
              <input
                id="wb-agc-guidance"
                type="range"
                min={AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.min}
                max={AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.max}
                step={AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.step}
                value={guidanceRadarPct}
                onChange={(e) => {
                  setGuidanceRadarPct(Number(e.target.value));
                  setSyncedExecLabel(null);
                }}
                data-testid="agc-slider-guidance"
              />
            </label>

            <label className="wb-slider-label" htmlFor="wb-agc-bg">
              <span className="wb-slider-head">
                <span>Background Display / Telemetry Jobs</span>
                <strong className="wb-mono">{backgroundDisplayPct}%</strong>
              </span>
              <input
                id="wb-agc-bg"
                type="range"
                min={AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.min}
                max={AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.max}
                step={AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.step}
                value={backgroundDisplayPct}
                onChange={(e) => {
                  setBackgroundDisplayPct(Number(e.target.value));
                  setSyncedExecLabel(null);
                }}
                data-testid="agc-slider-bg"
              />
            </label>
          </div>

          {/* Live Executive Resource KPIs */}
          <div className="wb-kpi-grid" data-testid="agc-kpi-grid">
            <div className="wb-kpi">
              <span className="wb-kpi-label">TOTAL CPU LOAD</span>
              <span className={`wb-kpi-val ${alarmToneClass}`}>{execResult.totalLoadPct}%</span>
            </div>
            <div className="wb-kpi">
              <span className="wb-kpi-label">POST-BAILOUT LOAD</span>
              <span className="wb-kpi-val is-cyan">{execResult.postRestartLoadPct}%</span>
            </div>
            <div className="wb-kpi">
              <span className="wb-kpi-label">CORE SETS USED</span>
              <span
                className={`wb-kpi-val ${execResult.coreSetsUsed > execResult.coreSetsMax ? "is-crimson" : "is-cyan"}`}
                data-testid="agc-core-sets"
              >
                {execResult.coreSetsUsed} / {execResult.coreSetsMax}
              </span>
            </div>
            <div className="wb-kpi">
              <span className="wb-kpi-label">VAC SLOTS USED</span>
              <span
                className={`wb-kpi-val ${execResult.alarmCode === "1201" ? "is-crimson" : "is-amber"}`}
                data-testid="agc-vac-slots"
              >
                {execResult.vacUsed} / {execResult.vacMax}
              </span>
            </div>
          </div>

          {/* Resource Saturation Bars */}
          <div className="wb-budget-box">
            <div className="wb-budget-head">
              <span>LUMINARY 099 RESOURCE POOLS</span>
              <span className="wb-mono">BAILOUT THRESHOLD: 100%</span>
            </div>

            <div className="wb-bar-item">
              <div className="wb-bar-meta">
                <span>Total CPU Load</span>
                <span className="wb-mono">{execResult.totalLoadPct}%</span>
              </div>
              <div className="wb-bar-track">
                <div
                  className={`wb-bar-fill ${execResult.bailoutTriggered ? "is-amber" : "is-emerald"}`}
                  style={{ width: `${cpuBarWidthPct}%` }}
                />
              </div>
            </div>

            <div className="wb-bar-item">
              <div className="wb-bar-meta">
                <span>
                  Core Sets ({execResult.coreSetsUsed}/{execResult.coreSetsMax})
                </span>
                <span className="wb-mono">
                  {execResult.coreSetsUsed > execResult.coreSetsMax ? "OVERFLOW!" : "OK"}
                </span>
              </div>
              <div className="wb-bar-track">
                <div
                  className={`wb-bar-fill ${execResult.coreSetsUsed > execResult.coreSetsMax ? "is-amber" : "is-cyan"}`}
                  style={{ width: `${coreBarWidthPct}%` }}
                />
              </div>
            </div>

            <div className="wb-bar-item">
              <div className="wb-bar-meta">
                <span>
                  VAC Areas ({execResult.vacUsed}/{execResult.vacMax})
                </span>
                <span className="wb-mono">
                  {execResult.alarmCode === "1201" ? "OVERFLOW!" : "OK"}
                </span>
              </div>
              <div className="wb-bar-track">
                <div
                  className={`wb-bar-fill ${execResult.alarmCode === "1201" ? "is-amber" : "is-cyan"}`}
                  style={{ width: `${vacBarWidthPct}%` }}
                />
              </div>
            </div>
          </div>

          {/* BAILOUT Verdict Callout */}
          <div
            className={`wb-callout ${execResult.bailoutTriggered ? "wb-callout--wall" : "wb-callout--ok"}`}
            role="status"
            data-testid="agc-verdict-callout"
          >
            <div className="wb-callout-title">{execResult.verdictTitle}</div>
            <p className="wb-callout-body">{execResult.verdictDetail}</p>
          </div>

          {/* Explicit Job-Survival Table */}
          <div className="wb-live-windows" data-testid="agc-job-survival-table">
            <div className="wb-section-head">
              <span>PRIORITY JOB SURVIVAL TABLE</span>
              <span className="wb-mono">
                {execResult.bailoutTriggered ? "BAILOUT ACTIVE" : "ALL JOBS RUNNING"}
              </span>
            </div>
            <div className="wb-window-list">
              {execResult.jobs.map((job) => {
                const pillTone =
                  job.status === "SURVIVES RESTART"
                    ? "is-emerald"
                    : job.status === "SHED TO RECOVER"
                      ? "is-muted"
                      : "is-cyan";
                return (
                  <div key={job.id} className="wb-window-row" data-testid={`agc-job-${job.id}`}>
                    <div className="wb-window-row-main">
                      <strong className="wb-window-row-title">
                        {job.name}{" "}
                        <span className="wb-mono" style={{ fontSize: "10px", opacity: 0.75 }}>
                          ({job.priorityLabel})
                        </span>
                      </strong>
                      <span className="wb-window-row-detail">{job.role}</span>
                    </div>
                    <span className={`wb-window-pill ${pillTone}`}>{job.status}</span>
                  </div>
                );
              })}
            </div>
          </div>
        </>
      ) : (
        <>
          <div className="wb-lab-intro">
            <div className="wb-lab-formula">e = ±d + k₁·ė + k₂·ė|ė|</div>
            <p className="wb-lab-caption">
              Adjust attitude error (e), angular rate (ė), and deadband width to see how Luminary's
              100 ms Digital Autopilot switches RCS jets on and off.
            </p>
          </div>

          {/* Deadband Toggle & Sync Row */}
          <div className="wb-seg-row" role="group" aria-label="DAP Deadband Mode">
            <button
              type="button"
              aria-pressed={!wideDeadband}
              className={`obs-btn wb-seg-btn ${!wideDeadband ? "is-active" : ""}`}
              onClick={() => {
                setWideDeadband(false);
                setSyncedDapLabel(null);
              }}
              data-testid="dap-deadband-tight"
            >
              TIGHT ±{DAP_TIGHT_DEADBAND_DEG.toFixed(1)}° (POWERED)
            </button>
            <button
              type="button"
              aria-pressed={wideDeadband}
              className={`obs-btn wb-seg-btn ${wideDeadband ? "is-active" : ""}`}
              onClick={() => {
                setWideDeadband(true);
                setSyncedDapLabel(null);
              }}
              data-testid="dap-deadband-wide"
            >
              WIDE ±{DAP_WIDE_DEADBAND_DEG.toFixed(1)}° (COAST)
            </button>
          </div>

          <div className="wb-action-row">
            <button
              type="button"
              className="obs-btn wb-btn-cyan"
              onClick={handleSyncLiveAgc}
              data-testid="dap-sync-live"
            >
              SYNC FROM LIVE AGC
            </button>
            <button
              type="button"
              className="obs-btn"
              onClick={() => {
                setAngleErrorDeg(0);
                setRateErrorDegPerSec(0);
                setSyncedDapLabel(null);
              }}
              data-testid="dap-center-origin"
            >
              CENTER (0°, 0°/s)
            </button>
          </div>

          {syncedDapLabel && (
            <div className="wb-sync-banner" data-testid="dap-synced-banner">
              SYNCED LIVE DAP: <strong>{syncedDapLabel}</strong>
            </div>
          )}

          {/* Live Jet Verdict Row */}
          <div className="wb-window-status-row">
            <span className={`wb-status-badge ${dapVerdictTone}`} data-testid="dap-jet-verdict">
              {dapResult.verdict}
            </span>
            <span className="wb-mono wb-miss-readout">
              e={formatSigned(dapResult.angleErrorDeg, 1)}° · ė=
              {formatSigned(dapResult.rateErrorDegPerSec, 1)}°/s
            </span>
          </div>

          {/* 2D SVG Phase-Plane Mini-Plot */}
          <div className="wb-schematic-card">
            <svg
              className="wb-schematic-svg"
              viewBox={`0 0 ${SVG_W} ${SVG_H}`}
              role="img"
              aria-label="Digital Autopilot phase plane showing switching parabolas, deadband corridor, and spacecraft operating point"
              data-testid="dap-phase-svg"
            >
              <defs>
                <clipPath id={clipId}>
                  <rect x={SVG_PAD_X} y={SVG_PAD_Y} width={PLOT_W} height={PLOT_H} />
                </clipPath>
              </defs>

              {/* Plot Frame */}
              <rect
                x={SVG_PAD_X}
                y={SVG_PAD_Y}
                width={PLOT_W}
                height={PLOT_H}
                fill="#060c17"
                stroke="#1e2d45"
                strokeWidth="1"
              />

              {/* Crosshair Axes (e = 0, edot = 0) */}
              <line
                x1={SVG_PAD_X}
                y1={toPlotY(0)}
                x2={SVG_PAD_X + PLOT_W}
                y2={toPlotY(0)}
                className="wb-svg-axis"
              />
              <line
                x1={toPlotX(0)}
                y1={SVG_PAD_Y}
                x2={toPlotX(0)}
                y2={SVG_PAD_Y + PLOT_H}
                className="wb-svg-axis"
              />

              {/* Shaded Coast Deadband Corridor & Switching Parabolas */}
              <g clipPath={`url(#${clipId})`}>
                <polygon
                  points={buildDeadbandCorridorPolygon(dapResult.lowerCurve, dapResult.upperCurve)}
                  fill="rgba(50, 245, 154, 0.11)"
                />
                <path
                  d={curveToSvgPath(dapResult.upperCurve)}
                  fill="none"
                  stroke="#ff9e2c"
                  strokeWidth="2"
                />
                <path
                  d={curveToSvgPath(dapResult.lowerCurve)}
                  fill="none"
                  stroke="#ff4655"
                  strokeWidth="2"
                />

                {/* Live Spacecraft Pitch Dot (if live telemetry present) */}
                {livePitchPoint && (
                  <circle
                    cx={livePitchPoint.x}
                    cy={livePitchPoint.y}
                    r="4"
                    fill="none"
                    stroke="#38e8ff"
                    strokeWidth="1.6"
                  />
                )}

                {/* User / Lab Operating Point Dot */}
                <circle
                  cx={toPlotX(dapResult.angleErrorDeg)}
                  cy={toPlotY(dapResult.rateErrorDegPerSec)}
                  r="5.5"
                  fill={dapDotColor}
                  stroke="#eef4ff"
                  strokeWidth="1.6"
                />
              </g>

              {/* Axis & Region Labels */}
              <text x={SVG_W / 2} y={SVG_H - 4} textAnchor="middle" className="wb-svg-muted-label">
                ATTITUDE ERROR e (-10° to +10°)
              </text>
              <text x={SVG_PAD_X + 4} y={SVG_PAD_Y + 11} className="wb-svg-note">
                -JET ZONE
              </text>
              <text
                x={SVG_PAD_X + PLOT_W - 4}
                y={SVG_PAD_Y + 11}
                textAnchor="end"
                className="wb-svg-tli-label"
              >
                +JET ZONE
              </text>
              <text
                x={SVG_PAD_X - 4}
                y={SVG_PAD_Y + 8}
                textAnchor="end"
                className="wb-svg-muted-label"
              >
                +4°/s
              </text>
              <text
                x={SVG_PAD_X - 4}
                y={SVG_PAD_Y + PLOT_H}
                textAnchor="end"
                className="wb-svg-muted-label"
              >
                -4°/s
              </text>
            </svg>

            <div className="wb-schematic-legend">
              <span>
                <span className="wb-dot wb-dot--emerald" />
                Coast Deadband (±{dapResult.deadbandDeg.toFixed(1)}°)
              </span>
              <span>
                <span className="wb-dot wb-dot--amber" />
                +JET Parabola
              </span>
              <span>
                <span
                  className="wb-dot"
                  style={{
                    background: "transparent",
                    border: "1.6px solid #38e8ff",
                    boxSizing: "border-box",
                  }}
                />
                Cyan Ring: Live Pitch
              </span>
            </div>
          </div>

          {/* Attitude Error & Rate Sliders */}
          <div className="wb-slider-group">
            <label className="wb-slider-label" htmlFor="wb-dap-error">
              <span className="wb-slider-head">
                <span>Attitude Error (e)</span>
                <strong className="wb-mono">{formatSigned(angleErrorDeg, 1)}°</strong>
              </span>
              <input
                id="wb-dap-error"
                type="range"
                min={DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.min}
                max={DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.max}
                step={DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.step}
                value={angleErrorDeg}
                onChange={(e) => {
                  setAngleErrorDeg(Number(e.target.value));
                  setSyncedDapLabel(null);
                }}
                data-testid="dap-slider-error"
              />
            </label>

            <label className="wb-slider-label" htmlFor="wb-dap-rate">
              <span className="wb-slider-head">
                <span>Angular Rate (ė)</span>
                <strong className="wb-mono">{formatSigned(rateErrorDegPerSec, 1)}°/s</strong>
              </span>
              <input
                id="wb-dap-rate"
                type="range"
                min={DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.min}
                max={DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.max}
                step={DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.step}
                value={rateErrorDegPerSec}
                onChange={(e) => {
                  setRateErrorDegPerSec(Number(e.target.value));
                  setSyncedDapLabel(null);
                }}
                data-testid="dap-slider-rate"
              />
            </label>
          </div>

          {/* DAP Switching Metrics */}
          <div className="wb-kpi-grid">
            <div className="wb-kpi">
              <span className="wb-kpi-label">UPPER SWITCH e₊(ė)</span>
              <span className="wb-kpi-val is-amber">
                {formatSigned(dapResult.upperSwitchAtRateDeg, 2)}°
              </span>
            </div>
            <div className="wb-kpi">
              <span className="wb-kpi-label">LOWER SWITCH e₋(ė)</span>
              <span className="wb-kpi-val is-crimson">
                {formatSigned(dapResult.lowerSwitchAtRateDeg, 2)}°
              </span>
            </div>
          </div>
        </>
      )}
    </div>
  );
}
