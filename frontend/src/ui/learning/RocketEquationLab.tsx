import { useMemo, useState } from "react";
import { APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG, type ObservatorySnapshot } from "../../contracts";
import {
  APOLLO_EOI_TLI_BUDGET_MPS,
  APOLLO_SATURN_V_STAGES,
  compareSingleTankVsSaturnV,
  computeSingleStageMetrics,
  extractLiveRocketParams,
} from "./rocketEquationLab";

export interface RocketEquationLabProps {
  snapshot: ObservatorySnapshot | null;
}

type RocketLabMode = "COMPARE" | "CUSTOM";

interface EnginePreset {
  readonly id: string;
  readonly label: string;
  readonly ispSec: number;
}

const ENGINE_PRESETS: readonly EnginePreset[] = [
  { id: "f1", label: "F-1 · 304 s", ispSec: 304 },
  { id: "sps", label: "SPS/DPS · 314 s", ispSec: 314 },
  { id: "j2", label: "J-2 LH2 · 421 s", ispSec: 421 },
];

const DEFAULT_PAYLOAD_TONNES = Math.round((APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG / 1000) * 2) / 2;
const DEFAULT_PROPELLANT_TONNES = Math.round(
  APOLLO_SATURN_V_STAGES.reduce((acc, stage) => acc + stage.propellantKg, 0) / 1000
);
const DEFAULT_DRY_FRACTION_PCT = 6.6;
const DEFAULT_ISP_SEC = 340;

const PAYLOAD_MIN_T = 0.5;
const PAYLOAD_MAX_T = 3000;
const PAYLOAD_STEP_T = 0.5;
const DRY_MIN_PCT = 2;
const DRY_MAX_PCT = 50;
const DRY_STEP_PCT = 0.1;
const PROP_MIN_T = 0.5;
const PROP_MAX_T = 3000;
const PROP_STEP_T = 0.5;
const ISP_MIN_SEC = 200;
const ISP_MAX_SEC = 500;
const ISP_STEP_SEC = 1;

function snapToSlider(value: number, min: number, max: number, step: number): number {
  const safe = Number.isFinite(value) ? value : min;
  const clamped = Math.min(max, Math.max(min, safe));
  const snapped = min + Math.round((clamped - min) / step) * step;
  const bounded = Math.min(max, Math.max(min, snapped));
  return Number(bounded.toFixed(step < 1 ? 1 : 0));
}

function formatTonnes(kg: number): string {
  if (!Number.isFinite(kg)) {
    return "∞ t";
  }
  const tonnes = kg / 1000;
  if (tonnes >= 1000) {
    return `${Math.round(tonnes).toLocaleString("en-US")} t`;
  }
  if (tonnes >= 10) {
    return `${tonnes.toFixed(1)} t`;
  }
  return `${tonnes.toFixed(2)} t`;
}

function formatDeltaV(mps: number): string {
  if (!Number.isFinite(mps)) {
    return "∞ m/s";
  }
  return `${Math.round(mps).toLocaleString("en-US")} m/s`;
}

/** Interactive Tsiolkovsky Rocket Equation & Saturn V Staging mini-calculator. */
export function RocketEquationLab({ snapshot }: RocketEquationLabProps) {
  const [mode, setMode] = useState<RocketLabMode>("COMPARE");
  const [payloadTonnes, setPayloadTonnes] = useState<number>(DEFAULT_PAYLOAD_TONNES);
  const [dryFractionPct, setDryFractionPct] = useState<number>(DEFAULT_DRY_FRACTION_PCT);
  const [propellantTonnes, setPropellantTonnes] = useState<number>(DEFAULT_PROPELLANT_TONNES);
  const [ispSec, setIspSec] = useState<number>(DEFAULT_ISP_SEC);
  const [syncedLabel, setSyncedLabel] = useState<string | null>(null);

  const singleInput = useMemo(
    () => ({
      payloadKg: payloadTonnes * 1000,
      structuralFraction: dryFractionPct / 100,
      propellantKg: propellantTonnes * 1000,
      ispSec,
      targetDeltaVMps: APOLLO_EOI_TLI_BUDGET_MPS,
    }),
    [payloadTonnes, dryFractionPct, propellantTonnes, ispSec]
  );

  const comparison = useMemo(() => compareSingleTankVsSaturnV(singleInput), [singleInput]);
  const single = useMemo(
    () => (mode === "COMPARE" ? comparison.singleStage : computeSingleStageMetrics(singleInput)),
    [mode, comparison.singleStage, singleInput]
  );

  const handleSyncLive = () => {
    const live = extractLiveRocketParams(snapshot);
    setPayloadTonnes(
      snapToSlider(live.payloadKg / 1000, PAYLOAD_MIN_T, PAYLOAD_MAX_T, PAYLOAD_STEP_T)
    );
    setDryFractionPct(
      snapToSlider(live.structuralFraction * 100, DRY_MIN_PCT, DRY_MAX_PCT, DRY_STEP_PCT)
    );
    setPropellantTonnes(
      snapToSlider(live.propellantKg / 1000, PROP_MIN_T, PROP_MAX_T, PROP_STEP_T)
    );
    setIspSec(snapToSlider(live.ispSec, ISP_MIN_SEC, ISP_MAX_SEC, ISP_STEP_SEC));
    setSyncedLabel(`${live.stageLabel} · ${live.engineLabel}`);
    setMode("CUSTOM");
  };

  const handleResetApollo11 = () => {
    setPayloadTonnes(DEFAULT_PAYLOAD_TONNES);
    setDryFractionPct(DEFAULT_DRY_FRACTION_PCT);
    setPropellantTonnes(DEFAULT_PROPELLANT_TONNES);
    setIspSec(DEFAULT_ISP_SEC);
    setSyncedLabel(null);
    setMode("COMPARE");
  };

  const payloadSliderMax = Math.min(
    PAYLOAD_MAX_T,
    Math.max(150, Math.ceil(payloadTonnes / 50) * 50)
  );
  const drySliderMax = Math.min(DRY_MAX_PCT, Math.max(25, Math.ceil(dryFractionPct / 5) * 5));
  const singleBudgetPctClamped = Math.min(100, Math.max(0, single.budgetPct));
  const saturnBudgetPctClamped = Math.min(100, Math.max(0, comparison.multiStage.budgetPct));
  const meetsBudget = single.deltaVMps >= APOLLO_EOI_TLI_BUDGET_MPS;

  return (
    <div className="wb-lab-panel" data-testid="rocket-equation-lab">
      <div className="wb-lab-intro">
        <div className="wb-lab-formula">Δv = Isp · g₀ · ln(m₀ / m_f)</div>
        <p className="wb-lab-caption">
          Explore why Apollo 11 needs three jettisoned stages instead of one giant fuel tank to
          reach the 12,500 m/s Earth-orbit + TLI budget.
        </p>
      </div>

      {/* Mode Switch */}
      <div className="wb-seg-row" role="tablist" aria-label="Rocket Equation Lab Mode">
        <button
          type="button"
          role="tab"
          aria-selected={mode === "COMPARE"}
          className={`obs-btn wb-seg-btn ${mode === "COMPARE" ? "is-active" : ""}`}
          onClick={() => setMode("COMPARE")}
          data-testid="rocket-mode-compare"
        >
          3-STAGE SATURN V VS. 1 TANK
        </button>
        <button
          type="button"
          role="tab"
          aria-selected={mode === "CUSTOM"}
          className={`obs-btn wb-seg-btn ${mode === "CUSTOM" ? "is-active" : ""}`}
          onClick={() => setMode("CUSTOM")}
          data-testid="rocket-mode-custom"
        >
          CUSTOM SINGLE-STAGE
        </button>
      </div>

      {/* Quick Sync / Reset Row */}
      <div className="wb-action-row">
        <button
          type="button"
          className="obs-btn wb-btn-cyan"
          onClick={handleSyncLive}
          data-testid="rocket-sync-live"
        >
          SYNC FROM LIVE SIM
        </button>
        <button
          type="button"
          className="obs-btn"
          onClick={handleResetApollo11}
          data-testid="rocket-reset"
        >
          RESET APOLLO 11
        </button>
      </div>

      {syncedLabel && (
        <div className="wb-sync-banner" data-testid="rocket-synced-banner">
          SYNCED STAGE: <strong>{syncedLabel}</strong>
        </div>
      )}

      {/* Sliders */}
      <div className="wb-slider-group">
        <label className="wb-slider-label" htmlFor="wb-rocket-payload">
          <span className="wb-slider-head">
            <span>Payload Mass</span>
            <strong className="wb-mono">{payloadTonnes.toFixed(1)} t</strong>
          </span>
          <input
            id="wb-rocket-payload"
            type="range"
            min={PAYLOAD_MIN_T}
            max={payloadSliderMax}
            step={PAYLOAD_STEP_T}
            value={payloadTonnes}
            onChange={(e) => {
              setPayloadTonnes(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="rocket-slider-payload"
          />
        </label>

        <label className="wb-slider-label" htmlFor="wb-rocket-dry">
          <span className="wb-slider-head">
            <span>Dry / Structural Fraction</span>
            <strong className="wb-mono">{dryFractionPct.toFixed(1)}%</strong>
          </span>
          <input
            id="wb-rocket-dry"
            type="range"
            min={DRY_MIN_PCT}
            max={drySliderMax}
            step={DRY_STEP_PCT}
            value={dryFractionPct}
            onChange={(e) => {
              setDryFractionPct(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="rocket-slider-dry"
          />
        </label>

        <label className="wb-slider-label" htmlFor="wb-rocket-prop">
          <span className="wb-slider-head">
            <span>Propellant Mass</span>
            <strong className="wb-mono">
              {propellantTonnes >= 100
                ? Math.round(propellantTonnes).toLocaleString("en-US")
                : propellantTonnes.toFixed(1)}{" "}
              t
            </strong>
          </span>
          <input
            id="wb-rocket-prop"
            type="range"
            min={PROP_MIN_T}
            max={PROP_MAX_T}
            step={PROP_STEP_T}
            value={propellantTonnes}
            onChange={(e) => {
              setPropellantTonnes(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="rocket-slider-propellant"
          />
        </label>

        <label className="wb-slider-label" htmlFor="wb-rocket-isp">
          <span className="wb-slider-head">
            <span>Engine Specific Impulse (Isp)</span>
            <strong className="wb-mono">{ispSec} s</strong>
          </span>
          <input
            id="wb-rocket-isp"
            type="range"
            min={ISP_MIN_SEC}
            max={ISP_MAX_SEC}
            step={ISP_STEP_SEC}
            value={ispSec}
            onChange={(e) => {
              setIspSec(Number(e.target.value));
              setSyncedLabel(null);
            }}
            data-testid="rocket-slider-isp"
          />
        </label>

        <div className="wb-preset-row" role="group" aria-label="Engine Isp Presets">
          {ENGINE_PRESETS.map((preset) => (
            <button
              key={preset.id}
              type="button"
              className={`obs-btn wb-preset-btn ${ispSec === preset.ispSec ? "is-active" : ""}`}
              onClick={() => {
                setIspSec(preset.ispSec);
                setSyncedLabel(null);
              }}
              data-testid={`rocket-preset-${preset.id}`}
            >
              {preset.label}
            </button>
          ))}
        </div>
      </div>

      {/* Live Output KPIs */}
      <div className="wb-kpi-grid" data-testid="rocket-kpi-grid">
        <div className="wb-kpi">
          <span className="wb-kpi-label">LIFTOFF MASS (m₀)</span>
          <span className="wb-kpi-val" data-testid="rocket-liftoff-mass">
            {formatTonnes(single.totalMassKg)}
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">MASS RATIO (m₀/m_f)</span>
          <span className="wb-kpi-val" data-testid="rocket-mass-ratio">
            {single.massRatio.toFixed(2)}×
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">SINGLE-TANK Δv</span>
          <span
            className={`wb-kpi-val ${meetsBudget ? "is-emerald" : "is-amber"}`}
            data-testid="rocket-delta-v"
          >
            {formatDeltaV(single.deltaVMps)}
          </span>
        </div>
        <div className="wb-kpi">
          <span className="wb-kpi-label">0-PAYLOAD CEILING</span>
          <span className="wb-kpi-val">{formatDeltaV(single.maxTheoreticalDeltaVMps)}</span>
        </div>
      </div>

      {/* Budget Bars vs Apollo 11 12,500 m/s Target */}
      <div className="wb-budget-box">
        <div className="wb-budget-head">
          <span>APOLLO 11 LEO + TLI BUDGET</span>
          <span className="wb-mono">
            {APOLLO_EOI_TLI_BUDGET_MPS.toLocaleString("en-US")} m/s TARGET
          </span>
        </div>

        <div className="wb-bar-item">
          <div className="wb-bar-meta">
            <span>1 Giant Tank</span>
            <span className="wb-mono">
              {formatDeltaV(single.deltaVMps)} ({single.budgetPct.toFixed(0)}%)
            </span>
          </div>
          <div className="wb-bar-track">
            <div
              className={`wb-bar-fill ${meetsBudget ? "is-emerald" : "is-amber"}`}
              style={{ width: `${singleBudgetPctClamped}%` }}
            />
          </div>
        </div>

        {mode === "COMPARE" && (
          <div className="wb-bar-item">
            <div className="wb-bar-meta">
              <span>3-Stage Saturn V</span>
              <span className="wb-mono">
                {formatDeltaV(comparison.multiStage.totalDeltaVMps)} (
                {comparison.multiStage.budgetPct.toFixed(0)}%)
              </span>
            </div>
            <div className="wb-bar-track">
              <div
                className="wb-bar-fill is-cyan"
                style={{ width: `${saturnBudgetPctClamped}%` }}
              />
            </div>
          </div>
        )}
      </div>

      {/* Structural Wall Callout */}
      <div
        className={`wb-callout ${single.singleStagePossible ? "wb-callout--ok" : "wb-callout--wall"}`}
        role="status"
        data-testid="rocket-structural-wall"
      >
        <div className="wb-callout-title">
          {single.singleStagePossible
            ? `SINGLE-STAGE SOLVABLE · NEEDS ${formatTonnes(single.requiredSingleStageMassKg)}`
            : "TSIOLKOVSKY STRUCTURAL WALL · IMPOSSIBLE IN 1 STAGE"}
        </div>
        <p className="wb-callout-body">{single.explanation}</p>
      </div>

      {/* 3-Stage Saturn V Breakdown */}
      {mode === "COMPARE" && (
        <div className="wb-stage-breakdown" data-testid="rocket-saturn-breakdown">
          <div className="wb-section-head">
            <span>SATURN V 3-STAGE BREAKDOWN</span>
            <span className="wb-mono">{formatTonnes(comparison.multiStage.liftoffMassKg)}</span>
          </div>
          <p className="wb-summary-note">{comparison.summary}</p>
          <div className="wb-stage-list">
            {comparison.multiStage.stages.map((stage) => (
              <div key={stage.id} className="wb-stage-card">
                <div className="wb-stage-card-top">
                  <strong>{stage.name}</strong>
                  <span className="wb-mono is-cyan">+{formatDeltaV(stage.deltaVMps)}</span>
                </div>
                <div className="wb-stage-card-meta">
                  <span>Isp {Math.round(stage.ispSec)} s</span>
                  <span>m₀/m_f {stage.massRatio.toFixed(2)}×</span>
                  <span>
                    {formatTonnes(stage.wetMassKg)} → {formatTonnes(stage.burnoutMassKg)}
                  </span>
                </div>
              </div>
            ))}
          </div>
        </div>
      )}
    </div>
  );
}
