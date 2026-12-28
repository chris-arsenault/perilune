import {
  LM_ASCENT_SPEC,
  type AscentManeuverId,
  type AscentRendezvousTelemetry,
  type MissionContinuityTelemetry,
  type MissionEvent,
  type RcsQuadId,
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
import {
  buildAscentRadarTrackPopup,
  buildAscentStagingApsPopup,
  buildPropulsionPopup,
} from "../popupContentInspectors";
import { MissionContinuitySection } from "./MissionContinuitySection";
import { MissionEventLog } from "./MissionEventLog";

export interface LmAscentVehicleSectionProps {
  vehicle: VehicleState6Dof;
  ascent: AscentRendezvousTelemetry;
  mission?: MissionContinuityTelemetry | null;
  events: readonly MissionEvent[];
}

const RCS_QUADS: readonly RcsQuadId[] = [1, 2, 3, 4];

function formatManeuverLabel(maneuver: AscentManeuverId): string {
  switch (maneuver) {
    case "P12_ASCENT":
      return "P12 ASCENT";
    case "CSI":
      return "P32 CSI";
    case "CDH":
      return "P33 CDH";
    case "TPI":
      return "P34 TPI";
    case "TPF":
      return "P35 TPF";
    case "DOCKING":
      return "DOCKING";
    case "NONE":
      return "COAST";
  }
}

function formatEta(seconds: number | null): string {
  if (seconds === null || !Number.isFinite(seconds)) {
    return "—";
  }
  const s = Math.max(0, seconds);
  if (s >= 3600) {
    const h = Math.floor(s / 3600);
    const m = Math.floor((s % 3600) / 60);
    return `${h}h ${String(m).padStart(2, "0")}m`;
  }
  if (s >= 60) {
    const m = Math.floor(s / 60);
    const rem = Math.floor(s % 60);
    return `${m}m ${String(rem).padStart(2, "0")}s`;
  }
  return `${s.toFixed(0)}s`;
}

export function LmAscentVehicleSection({
  vehicle,
  ascent,
  mission = null,
  events,
}: LmAscentVehicleSectionProps) {
  const explain = useExplain();
  const { mass, propellant, rcsJets } = vehicle;

  const apsPct = Math.max(0, Math.min(100, safeFinite(ascent.apsPropellantPct, 0)));
  const rcsPropKg = Math.max(0, safeFinite(propellant.rcsPropellantKg, 0));
  const rcsPropInitKg = Math.max(0, safeFinite(propellant.rcsPropellantInitialKg, 0));
  const rcsPct =
    rcsPropInitKg > 0 ? Math.max(0, Math.min(100, (rcsPropKg / rcsPropInitKg) * 100)) : 0;
  const nearTpiElevation =
    !ascent.docked && Math.abs(safeFinite(ascent.csmElevationDeg, 0) - 26.6) <= 4.0;
  const apsThrustDisplay = ascent.apsIgnited
    ? formatThrust(ascent.apsThrustN || LM_ASCENT_SPEC.apsThrustVacN)
    : "0.0 kN";

  return (
    <div className="obs-inspector-stack" data-testid="vehicle-inspector">
      {/* Pyrotechnic Staging & RS-18 APS Propulsion */}
      <section
        className="obs-subpanel"
        aria-label="Pyrotechnic Staging and RS-18 APS Propulsion"
        data-testid="ascent-staging-panel"
      >
        <header
          className="obs-subpanel-header"
          {...explain(
            "ascent-staging-hdr",
            () => buildAscentStagingApsPopup("STAGING", vehicle, ascent),
            "left"
          )}
        >
          <span className="obs-subhead">STAGING &amp; RS-18 APS</span>
          <span
            className={`obs-micro-tag ${
              ascent.staged ? "obs-micro-tag--amber" : "obs-micro-tag--emerald"
            }`}
            data-testid="ascent-staged-badge"
          >
            {ascent.staged ? "STAGED · DESCENT LEFT BEHIND" : "MATED ON PAD"}
          </span>
        </header>

        <div
          className="obs-saturn-discrete-strip"
          aria-label="Ascent Propulsion Status"
          {...explain(
            "ascent-staging-flags",
            () => buildAscentStagingApsPopup("STAGING", vehicle, ascent),
            "left"
          )}
        >
          <span className={`obs-flag ${ascent.apsIgnited ? "is-on obs-flag--amber" : ""}`}>
            {ascent.apsIgnited ? "APS BURN · 15.57 kN" : "RS-18 APS OFF"}
          </span>
          <span className="obs-flag is-on obs-flag--cyan">
            FIXED · {safeFinite(ascent.apsIspSec, LM_ASCENT_SPEC.apsIspVacSec).toFixed(0)}s Isp
          </span>
          {ascent.docked && (
            <span className="obs-flag is-on obs-flag--emerald" data-testid="ascent-docked-flag">
              HARD DOCK
            </span>
          )}
        </div>

        <div
          className="obs-exec-bar-row obs-exec-bar-row--prop-tree"
          data-testid="ascent-aps-prop"
          {...explain(
            "ascent-aps-prop",
            () => buildAscentStagingApsPopup("APS_PROP", vehicle, ascent),
            "left"
          )}
        >
          <span className="obs-micro-label">APS PROP</span>
          <div className="obs-meter">
            <div
              className={`obs-meter-fill ${
                apsPct < 5
                  ? "obs-meter-fill--crimson"
                  : apsPct < 15
                    ? "obs-meter-fill--amber"
                    : "obs-meter-fill--emerald"
              }`}
              style={{ width: `${apsPct.toFixed(1)}%` }}
            />
          </div>
          <span className="obs-mono-val">{formatMass(ascent.apsPropellantKg)}</span>
        </div>

        <div
          className="obs-exec-bar-row obs-exec-bar-row--prop-tree"
          data-testid="ascent-rcs-prop"
          {...explain(
            "ascent-rcs-prop",
            () => buildAscentStagingApsPopup("RCS_PROP", vehicle, ascent),
            "left"
          )}
        >
          <span className="obs-micro-label">RCS PROP</span>
          <div className="obs-meter">
            <div
              className="obs-meter-fill obs-meter-fill--cyan"
              style={{ width: `${rcsPct.toFixed(1)}%` }}
            />
          </div>
          <span className="obs-mono-val">{formatMass(rcsPropKg)}</span>
        </div>

        <div
          className="obs-kv-group"
          data-testid="ascent-aps-metrics"
          {...explain(
            "ascent-aps-metrics",
            () => buildAscentStagingApsPopup("METRICS", vehicle, ascent),
            "left"
          )}
        >
          <div className="obs-kv">
            <span>RS-18 THRUST</span>
            <span className={`obs-val ${ascent.apsIgnited ? "obs-txt-amber" : "obs-txt-dim"}`}>
              {apsThrustDisplay}
            </span>
          </div>
          <div className="obs-kv">
            <span>APS REMAINING</span>
            <span className="obs-val obs-txt-emerald">
              {apsPct.toFixed(1)}% · {formatMass(ascent.apsPropellantKg)}
            </span>
          </div>
          <div className="obs-kv">
            <span>VAC Isp</span>
            <span className="obs-val">
              {safeFinite(ascent.apsIspSec, LM_ASCENT_SPEC.apsIspVacSec).toFixed(1)} s
            </span>
          </div>
          <div className="obs-kv">
            <span>VGO / BURN TGO</span>
            <span className="obs-val obs-txt-cyan">
              {safeFinite(ascent.velocityToGoMps, 0).toFixed(1)} m/s ·{" "}
              {safeFinite(ascent.timeToCutoffSec, 0).toFixed(1)} s
            </span>
          </div>
          <div className="obs-kv">
            <span>TOTAL / DRY MASS</span>
            <span className="obs-val">
              {formatMass(mass.totalMassKg)} / {formatMass(mass.dryMassKg)}
            </span>
          </div>
        </div>
      </section>

      {/* Rendezvous Radar & CSM-107 Columbia Track */}
      <section
        className="obs-subpanel"
        aria-label="Rendezvous Radar and CSM-107 Columbia Track"
        data-testid="ascent-radar-panel"
      >
        <header
          className="obs-subpanel-header"
          {...explain(
            "ascent-rr-hdr",
            () => buildAscentRadarTrackPopup("RADAR_TRACK", ascent),
            "left"
          )}
        >
          <span className="obs-subhead">RENDEZVOUS RADAR &amp; CSM-107</span>
          <span
            className={`obs-micro-tag ${
              ascent.docked || ascent.radarLocked ? "obs-micro-tag--emerald" : ""
            }`}
            data-testid="ascent-rr-badge"
          >
            {ascent.docked ? "HARD DOCK" : ascent.radarLocked ? "RR LOCK" : "SEARCH"}
          </span>
        </header>

        <div
          className="obs-profile-grid"
          {...explain(
            "ascent-rr-grid",
            () => buildAscentRadarTrackPopup("RADAR_TRACK", ascent),
            "left"
          )}
        >
          <div className="obs-metric-tile" data-testid="ascent-csm-range">
            <span>CSM RANGE</span>
            <strong className="obs-txt-cyan">{formatDistance(ascent.csmRangeM)}</strong>
          </div>
          <div className="obs-metric-tile" data-testid="ascent-csm-rate">
            <span>RANGE RATE</span>
            <strong
              className={
                ascent.csmRangeRateMps < -0.5
                  ? "obs-txt-emerald"
                  : ascent.csmRangeRateMps > 0.5
                    ? "obs-txt-amber"
                    : "obs-txt-primary"
              }
            >
              {formatSpeed(ascent.csmRangeRateMps, true)}
            </strong>
          </div>
          <div className="obs-metric-tile" data-testid="ascent-csm-elev">
            <span>ELEVATION</span>
            <strong className={nearTpiElevation ? "obs-txt-amber" : "obs-txt-cyan"}>
              {safeFinite(ascent.csmElevationDeg, 0).toFixed(1)}°
            </strong>
          </div>
          <div className="obs-metric-tile" data-testid="ascent-csm-phase">
            <span>PHASE ANG</span>
            <strong>{formatSigned(ascent.csmPhaseAngleDeg, 1)}°</strong>
          </div>
          <div className="obs-metric-tile" data-testid="ascent-delta-alt">
            <span>Δh COELLIP</span>
            <strong className="obs-txt-emerald">{formatDistance(ascent.deltaAltitudeM)}</strong>
          </div>
          <div className="obs-metric-tile" data-testid="ascent-csm-alt">
            <span>CSM ALT</span>
            <strong>{formatDistance(ascent.csmAltitudeM)}</strong>
          </div>
        </div>

        <div
          className="obs-kv-group"
          data-testid="ascent-orbit-kv"
          {...explain(
            "ascent-orbit-kv",
            () => buildAscentRadarTrackPopup("LUNAR_ORBIT", ascent),
            "left"
          )}
        >
          <div className="obs-kv">
            <span>LUNAR ORBIT (Pe × Ap)</span>
            <span className="obs-val obs-txt-emerald" data-testid="ascent-lunar-orbit">
              {formatDistance(ascent.lunarOrbitPeriluneAltM)} ×{" "}
              {formatDistance(ascent.lunarOrbitApoluneAltM)}
            </span>
          </div>
          <div className="obs-kv">
            <span>ECCENTRICITY</span>
            <span className="obs-val">
              {safeFinite(ascent.lunarOrbitEccentricity, 0).toFixed(4)}
            </span>
          </div>
          <div className="obs-kv">
            <span>ACTIVE MANEUVER</span>
            <span className="obs-val obs-txt-cyan">
              {formatManeuverLabel(ascent.activeManeuver)}
            </span>
          </div>
          {(ascent.nextManeuverEtaSec !== null || ascent.nextManeuverDvMps !== null) && (
            <div className="obs-kv" data-testid="ascent-next-maneuver">
              <span>NEXT MANEUVER</span>
              <span className="obs-val obs-txt-amber">
                ETA {formatEta(ascent.nextManeuverEtaSec)}
                {ascent.nextManeuverDvMps !== null
                  ? ` · ΔV ${safeFinite(ascent.nextManeuverDvMps, 0).toFixed(1)} m/s`
                  : ""}
              </span>
            </div>
          )}
        </div>
      </section>

      {/* 16-Jet LM Ascent Stage RCS */}
      <section className="obs-subpanel" aria-label="16-Jet LM Ascent Stage RCS">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">16-JET LM RCS (4 QUADS)</span>
          <span className="obs-micro-tag obs-micro-tag--cyan">445 N · R-4D</span>
        </header>

        <div className="obs-rcs-quads" aria-label="16-Jet RCS Quads">
          {RCS_QUADS.map((quadId) => {
            const jets = rcsJets.filter((j) => j.quad === quadId);
            return (
              <div key={quadId} className="obs-rcs-quad">
                <span className="obs-rcs-quad-title">QUAD {quadId}</span>
                <div className="obs-rcs-jet-row">
                  {jets.map((jet) => (
                    <div
                      key={jet.id}
                      className={`obs-rcs-jet ${jet.firing ? "is-firing" : ""}`}
                      {...explain(
                        `jet-${jet.id}`,
                        () => buildPropulsionPopup("RCS_JET", vehicle, jet),
                        "left"
                      )}
                    >
                      <span className="obs-rcs-jet-id">{jet.id.replace(/^Q\d-/, "")}</span>
                      <span className="obs-rcs-jet-pulses">{jet.pulseCount}</span>
                    </div>
                  ))}
                </div>
              </div>
            );
          })}
        </div>
      </section>

      {mission && <MissionContinuitySection mission={mission} ascent={ascent} />}

      <MissionEventLog events={events} />
    </div>
  );
}
