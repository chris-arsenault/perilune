import {
  CM_REENTRY_SPEC,
  CSM_SPEC,
  type MissionContinuityTelemetry,
  type MissionEvent,
  type RcsQuadId,
  type ReentryTelemetry,
  type VehicleState6Dof,
} from "../../contracts";
import {
  formatDistance,
  formatMass,
  formatSigned,
  formatSpeed,
  formatThrust,
  safeFinite,
} from "../format";
import { useExplain } from "../observatoryPopupContext";
import { formatHudDistance } from "../orbitalStats";
import {
  buildCsmRcsJetPopup,
  buildReentryElsPopup,
  buildReentryStackPopup,
  buildReentryThermalPopup,
} from "../popupContentInspectors";
import { MissionContinuitySection } from "./MissionContinuitySection";
import { MissionEventLog } from "./MissionEventLog";

export interface CmReentryVehicleSectionProps {
  vehicle: VehicleState6Dof;
  reentry: ReentryTelemetry;
  mission?: MissionContinuityTelemetry | null;
  events: readonly MissionEvent[];
}

const RCS_QUADS: readonly RcsQuadId[] = [1, 2, 3, 4];

function formatDrogueStatus(reentry: ReentryTelemetry): { label: string; toneClass: string } {
  const frac = Math.max(0, Math.min(1, safeFinite(reentry.drogueDeployFrac, 0)));
  if (reentry.splashedDown || (reentry.mainChutesDeployed && frac < 0.05)) {
    return { label: "CUT AWAY", toneClass: "obs-txt-dim" };
  }
  if (!reentry.drogueDeployed && frac <= 0.001) {
    return { label: "STOWED", toneClass: "obs-txt-dim" };
  }
  if (frac >= 0.999) {
    return { label: "DEPLOYED", toneClass: "obs-txt-cyan" };
  }
  return { label: `DEPLOYING ${Math.round(frac * 100)}%`, toneClass: "obs-txt-amber" };
}

function formatMainChutesStatus(reentry: ReentryTelemetry): { label: string; toneClass: string } {
  if (reentry.splashedDown) {
    return { label: "CUT AWAY", toneClass: "obs-txt-emerald" };
  }
  const frac = Math.max(0, Math.min(1, safeFinite(reentry.mainChutesDeployFrac, 0)));
  if (!reentry.mainChutesDeployed && frac <= 0.001) {
    return { label: "STOWED", toneClass: "obs-txt-dim" };
  }
  if (frac >= 0.999) {
    return { label: "FULL CANOPY", toneClass: "obs-txt-emerald" };
  }
  return { label: `REEFED ${Math.round(frac * 100)}%`, toneClass: "obs-txt-amber" };
}

export function CmReentryVehicleSection({
  vehicle,
  reentry,
  mission = null,
  events,
}: CmReentryVehicleSectionProps) {
  const explain = useExplain();
  const { mass, rcsJets } = vehicle;

  const spsPropKg = Math.max(0, safeFinite(reentry.spsPropellantKg, 0));
  const spsPct =
    CSM_SPEC.spsPropellantLoadedKg > 0
      ? Math.max(0, Math.min(100, (spsPropKg / CSM_SPEC.spsPropellantLoadedKg) * 100))
      : 0;
  const cmRcsPropKg = Math.max(0, safeFinite(reentry.cmRcsPropellantKg, 0));
  const cmRcsInitKg = Math.max(
    1,
    safeFinite(reentry.cmRcsPropellantInitialKg, CM_REENTRY_SPEC.cmRcsPropellantKg)
  );
  const cmRcsPct = Math.max(0, Math.min(100, (cmRcsPropKg / cmRcsInitKg) * 100));

  const tempK = Math.round(safeFinite(reentry.heatShieldTempK, 300));
  const heatFlux = safeFinite(reentry.heatFluxWcm2, 0);
  const heatLoad = Math.round(safeFinite(reentry.heatLoadJcm2, 0));
  const ablatedKg = safeFinite(reentry.avcoatAblatedKg, 0);
  const gLoad = safeFinite(reentry.gLoad, 0);
  const peakGLoad = safeFinite(reentry.peakGLoad, 0);
  const machNumber = safeFinite(reentry.machNumber, 0);
  const dynPressureKpa = safeFinite(reentry.dynamicPressurePa, 0) / 1000;
  const bankDeg = safeFinite(reentry.bankAngleDeg, 0);
  const cmdBankDeg = safeFinite(reentry.commandedBankAngleDeg, 0);
  const liftToDrag = safeFinite(reentry.liftToDrag, 0);
  const plasmaPct = Math.round(
    Math.max(0, Math.min(1, safeFinite(reentry.plasmaIntensity, 0))) * 100
  );
  const gammaDeg = safeFinite(reentry.flightPathAngleDeg, 0);
  const teiVgo = safeFinite(reentry.teiVgoMps, 0);
  const teiTgo = safeFinite(reentry.teiBurnTimeRemSec, 0);
  const spsThrustDisplay = reentry.spsIgnited
    ? formatThrust(safeFinite(reentry.spsThrustN, CSM_SPEC.spsThrustVacN))
    : "0.0 kN";

  const drogue = formatDrogueStatus(reentry);
  const mains = formatMainChutesStatus(reentry);
  const elsBadgeLabel = reentry.splashedDown
    ? "SPLASHDOWN"
    : reentry.mainChutesDeployed
      ? "3× MAINS"
      : reentry.drogueDeployed
        ? "2× DROGUES"
        : "ELS ARMED";
  const elsBadgeTone =
    reentry.splashedDown || reentry.mainChutesDeployed
      ? "obs-micro-tag--emerald"
      : reentry.drogueDeployed
        ? "obs-micro-tag--cyan"
        : "";

  const activeQuads = RCS_QUADS.filter((q) => rcsJets.some((j) => j.quad === q));

  return (
    <div className="obs-inspector-stack" data-testid="vehicle-inspector">
      {/* Return Stack & TEI Propulsion */}
      <section
        className="obs-subpanel"
        aria-label="Return Stack and TEI Propulsion"
        data-testid="reentry-stack-panel"
      >
        <header
          className="obs-subpanel-header"
          {...explain(
            "reentry-stack-hdr",
            () => buildReentryStackPopup("STACK", vehicle, reentry),
            "left"
          )}
        >
          <span className="obs-subhead">RETURN STACK &amp; TEI PROPULSION</span>
          <span
            className={`obs-micro-tag ${
              reentry.smJettisoned ? "obs-micro-tag--amber" : "obs-micro-tag--cyan"
            }`}
            data-testid="reentry-stack-badge"
          >
            {reentry.smJettisoned ? "CM-107 SOLO" : "CSM-107 RETURN"}
          </span>
        </header>

        <div
          className="obs-saturn-discrete-strip"
          aria-label="Return Stack Configuration Flags"
          {...explain(
            "reentry-stack-flags",
            () => buildReentryStackPopup("STACK", vehicle, reentry),
            "left"
          )}
        >
          <span
            className={`obs-flag ${reentry.lmJettisoned ? "is-on obs-flag--cyan" : ""}`}
            data-testid="reentry-lm-jett-flag"
          >
            {reentry.lmJettisoned ? "LM JETTISONED" : "LM MATED"}
          </span>
          <span
            className={`obs-flag ${reentry.smJettisoned ? "is-on obs-flag--amber" : ""}`}
            data-testid="reentry-sm-jett-flag"
          >
            {reentry.smJettisoned ? "SM JETTISONED" : "SM ATTACHED"}
          </span>
          {reentry.smJettisoned && (
            <span className="obs-flag is-on obs-flag--emerald" data-testid="reentry-cm-solo-flag">
              CM-107 SOLO
            </span>
          )}
          <span
            className={`obs-flag ${reentry.spsIgnited ? "is-on obs-flag--amber" : ""}`}
            data-testid="reentry-sps-flag"
          >
            {reentry.spsIgnited ? "SPS BURN · 91.2 kN" : "AJ10-137 OFF"}
          </span>
        </div>

        <div
          className="obs-exec-bar-row obs-exec-bar-row--prop-tree"
          data-testid="reentry-sps-prop"
          {...explain(
            "reentry-sps-prop",
            () => buildReentryStackPopup("SPS_PROP", vehicle, reentry),
            "left"
          )}
        >
          <span className="obs-micro-label">SPS PROP</span>
          <div className="obs-meter">
            <div
              className={`obs-meter-fill ${
                reentry.smJettisoned
                  ? ""
                  : spsPct < 10
                    ? "obs-meter-fill--crimson"
                    : spsPct < 25
                      ? "obs-meter-fill--amber"
                      : "obs-meter-fill--cyan"
              }`}
              style={{ width: `${reentry.smJettisoned ? 0 : spsPct.toFixed(1)}%` }}
            />
          </div>
          <span className="obs-mono-val">
            {reentry.smJettisoned ? "JETT" : formatMass(spsPropKg)}
          </span>
        </div>

        <div
          className="obs-exec-bar-row obs-exec-bar-row--prop-tree"
          data-testid="reentry-cmrcs-prop"
          {...explain(
            "reentry-cmrcs-prop",
            () => buildReentryStackPopup("CMRCS_PROP", vehicle, reentry),
            "left"
          )}
        >
          <span className="obs-micro-label">CM-RCS</span>
          <div className="obs-meter">
            <div
              className={`obs-meter-fill ${
                cmRcsPct < 10
                  ? "obs-meter-fill--crimson"
                  : cmRcsPct < 25
                    ? "obs-meter-fill--amber"
                    : "obs-meter-fill--emerald"
              }`}
              style={{ width: `${cmRcsPct.toFixed(1)}%` }}
            />
          </div>
          <span className="obs-mono-val">{formatMass(cmRcsPropKg)}</span>
        </div>

        <div
          className="obs-kv-group"
          data-testid="reentry-stack-metrics"
          {...explain(
            "reentry-stack-metrics",
            () => buildReentryStackPopup("METRICS", vehicle, reentry),
            "left"
          )}
        >
          <div className="obs-kv">
            <span>AJ10-137 SPS</span>
            <span className={`obs-val ${reentry.spsIgnited ? "obs-txt-amber" : "obs-txt-dim"}`}>
              {reentry.smJettisoned ? "JETTISONED" : spsThrustDisplay}
            </span>
          </div>
          <div className="obs-kv">
            <span>TEI VGO / BURN TGO</span>
            <span className="obs-val obs-txt-cyan">
              {teiVgo.toFixed(1)} m/s · {teiTgo.toFixed(1)} s
            </span>
          </div>
          <div className="obs-kv">
            <span>EARTH DIST / ALT</span>
            <span className="obs-val">
              {formatHudDistance(reentry.earthDistanceM)} ·{" "}
              {formatHudDistance(reentry.earthAltitudeM)}
            </span>
          </div>
          <div className="obs-kv">
            <span>FLIGHT PATH (γ)</span>
            <span className="obs-val obs-txt-cyan">{formatSigned(gammaDeg, 2)}°</span>
          </div>
          <div className="obs-kv">
            <span>TOTAL / DRY MASS</span>
            <span className="obs-val">
              {formatMass(mass.totalMassKg)} / {formatMass(mass.dryMassKg)}
            </span>
          </div>
        </div>
      </section>

      {/* AVCOAT Heat Shield & Hypersonic Entry */}
      <section
        className="obs-subpanel"
        aria-label="AVCOAT Heat Shield and Hypersonic Entry"
        data-testid="reentry-thermal-panel"
      >
        <header
          className="obs-subpanel-header"
          {...explain("reentry-thermal-hdr", () => buildReentryThermalPopup(reentry), "left")}
        >
          <span className="obs-subhead">AVCOAT HEAT SHIELD &amp; ENTRY</span>
          <span
            className={`obs-micro-tag ${
              reentry.commBlackout
                ? "obs-micro-tag--crimson obs-pill--blackout-flash"
                : "obs-micro-tag--emerald"
            }`}
            data-testid="reentry-comm-status"
          >
            {reentry.commBlackout ? "COMM BLACKOUT" : "S-BAND NOMINAL"}
          </span>
        </header>

        <div
          className="obs-profile-grid"
          {...explain("reentry-thermal-grid", () => buildReentryThermalPopup(reentry), "left")}
        >
          <div className="obs-metric-tile" data-testid="reentry-shield-temp">
            <span>HEAT SHIELD</span>
            <strong
              className={
                tempK >= 1800 ? "obs-txt-crimson" : tempK >= 700 ? "obs-txt-amber" : "obs-txt-cyan"
              }
            >
              {tempK.toLocaleString()} K
            </strong>
          </div>
          <div className="obs-metric-tile" data-testid="reentry-heat-flux">
            <span>HEAT FLUX</span>
            <strong
              className={
                heatFlux >= 100
                  ? "obs-txt-crimson"
                  : heatFlux >= 15
                    ? "obs-txt-amber"
                    : "obs-txt-primary"
              }
            >
              {heatFlux.toFixed(1)} W/cm²
            </strong>
          </div>
          <div className="obs-metric-tile" data-testid="reentry-gload">
            <span>G-LOAD / PEAK</span>
            <strong
              className={
                gLoad >= 5.0
                  ? "obs-txt-crimson"
                  : gLoad >= 2.0
                    ? "obs-txt-amber"
                    : "obs-txt-emerald"
              }
            >
              {gLoad.toFixed(2)}G / {peakGLoad.toFixed(1)}G
            </strong>
          </div>
          <div className="obs-metric-tile" data-testid="reentry-mach">
            <span>MACH NUMBER</span>
            <strong className="obs-txt-cyan">M {machNumber.toFixed(1)}</strong>
          </div>
          <div className="obs-metric-tile" data-testid="reentry-dynq">
            <span>DYN PRESS (q)</span>
            <strong>{dynPressureKpa.toFixed(1)} kPa</strong>
          </div>
          <div className="obs-metric-tile" data-testid="reentry-bank">
            <span>BANK / CMD</span>
            <strong className="obs-txt-violet">
              {formatSigned(bankDeg, 0)}° / {formatSigned(cmdBankDeg, 0)}°
            </strong>
          </div>
        </div>

        <div
          className="obs-kv-group"
          data-testid="reentry-thermal-kv"
          {...explain("reentry-thermal-kv", () => buildReentryThermalPopup(reentry), "left")}
        >
          <div className="obs-kv">
            <span>HEAT LOAD (CUM)</span>
            <span className="obs-val obs-txt-amber">{heatLoad.toLocaleString()} J/cm²</span>
          </div>
          <div className="obs-kv">
            <span>AVCOAT ABLATED</span>
            <span className="obs-val">{ablatedKg.toFixed(2)} kg</span>
          </div>
          <div className="obs-kv">
            <span>LIFT-TO-DRAG (L/D)</span>
            <span className="obs-val obs-txt-cyan">{liftToDrag.toFixed(2)}</span>
          </div>
          <div className="obs-kv">
            <span>PLASMA SHEATH</span>
            <span
              className={`obs-val ${
                plasmaPct >= 50
                  ? "obs-txt-crimson"
                  : plasmaPct >= 10
                    ? "obs-txt-amber"
                    : "obs-txt-dim"
              }`}
            >
              {plasmaPct}%
            </span>
          </div>
        </div>
      </section>

      {/* Earth Landing System (ELS) & Pacific Recovery */}
      <section
        className="obs-subpanel"
        aria-label="Earth Landing System and Pacific Recovery"
        data-testid="reentry-els-panel"
      >
        <header
          className="obs-subpanel-header"
          {...explain("reentry-els-hdr", () => buildReentryElsPopup(reentry), "left")}
        >
          <span className="obs-subhead">EARTH LANDING SYSTEM (ELS)</span>
          <span className={`obs-micro-tag ${elsBadgeTone}`} data-testid="reentry-els-badge">
            {elsBadgeLabel}
          </span>
        </header>

        <div
          className="obs-kv-group"
          {...explain("reentry-els-kv", () => buildReentryElsPopup(reentry), "left")}
        >
          <div className="obs-kv" data-testid="reentry-drogue-status">
            <span>2× DROGUE CHUTES</span>
            <span className={`obs-val ${drogue.toneClass}`}>{drogue.label}</span>
          </div>
          <div className="obs-kv" data-testid="reentry-main-status">
            <span>3× MAIN RINGSAILS</span>
            <span className={`obs-val ${mains.toneClass}`}>{mains.label}</span>
          </div>
          <div className="obs-kv" data-testid="reentry-splashdown-status">
            <span>SPLASHDOWN</span>
            <span className={`obs-val ${reentry.splashedDown ? "obs-txt-emerald" : "obs-txt-dim"}`}>
              {reentry.splashedDown
                ? `CONFIRMED · ${formatSpeed(reentry.splashdownSpeedMps ?? 0)}`
                : "AIRBORNE"}
            </span>
          </div>
          <div className="obs-kv" data-testid="reentry-hornet-range">
            <span>USS HORNET (CV-12)</span>
            <span className="obs-val obs-txt-cyan">{formatDistance(reentry.rangeToHornetM)}</span>
          </div>
        </div>
      </section>

      {/* 12-Jet CM-RCS / SM-RCS Matrix */}
      <section
        className="obs-subpanel"
        aria-label="Command and Service Module RCS Thrusters"
        data-testid="reentry-rcs-panel"
      >
        <header className="obs-subpanel-header">
          <span className="obs-subhead">
            {reentry.smJettisoned ? "12-JET CM-RCS (SE-8 RINGS)" : "SM-RCS / 12-JET CM-RCS"}
          </span>
          <span className="obs-micro-tag obs-micro-tag--emerald">
            {reentry.smJettisoned ? "414 N · 290s" : formatMass(cmRcsPropKg)}
          </span>
        </header>

        {rcsJets.length === 0 ? (
          <div className="obs-rcs-standby" data-testid="reentry-rcs-standby">
            RCS MANIFOLD STANDBY — COASTING
          </div>
        ) : (
          <div className="obs-rcs-quads" aria-label="CM and SM RCS Quads">
            {(activeQuads.length > 0 ? activeQuads : RCS_QUADS).map((quadId) => {
              const jets = rcsJets.filter((j) => j.quad === quadId);
              return (
                <div key={quadId} className="obs-rcs-quad">
                  <span className="obs-rcs-quad-title">
                    {reentry.smJettisoned ? `CM-Q${quadId}` : `QUAD ${quadId}`}
                  </span>
                  <div className="obs-rcs-jet-row">
                    {jets.map((jet) => (
                      <div
                        key={jet.id}
                        className={`obs-rcs-jet ${jet.firing ? "is-firing" : ""}`}
                        {...explain(
                          `cm-jet-${jet.id}`,
                          () => buildCsmRcsJetPopup(jet, reentry.smJettisoned),
                          "left"
                        )}
                      >
                        <span className="obs-rcs-jet-id">
                          {jet.id.replace(/^(?:(?:SM-)?Q\d-|CM-)/, "")}
                        </span>
                        <span className="obs-rcs-jet-pulses">{jet.pulseCount}</span>
                      </div>
                    ))}
                  </div>
                </div>
              );
            })}
          </div>
        )}
      </section>

      {mission && <MissionContinuitySection mission={mission} reentry={reentry} />}

      <MissionEventLog events={events} />
    </div>
  );
}
