import {
  CSM_SPEC,
  EARTH_BODY,
  MOON_BODY,
  RAD_TO_DEG,
  SIVB_TLI_SPEC,
  type CislunarTelemetry,
  type LvdcSnapshot,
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
import { formatHudDistance, resolveActivePropulsion } from "../orbitalStats";
import {
  buildCsmAstroPopup,
  buildCsmPropulsionPopup,
  buildCsmRcsJetPopup,
  buildCsmStackPopup,
} from "../popupContentInspectors";
import { buildLvdcAuthorityPopup } from "../popupContentTopBar";
import { GimbalCrosshairSvg } from "./GimbalCrosshairSvg";
import { MissionContinuitySection } from "./MissionContinuitySection";
import { MissionEventLog } from "./MissionEventLog";

export interface CsmVehicleSectionProps {
  vehicle: VehicleState6Dof;
  cislunar: CislunarTelemetry;
  lvdc?: LvdcSnapshot | null;
  mission?: MissionContinuityTelemetry | null;
  events: readonly MissionEvent[];
}

const RCS_QUADS: readonly RcsQuadId[] = [1, 2, 3, 4];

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

function formatStackConfigLabel(config: CislunarTelemetry["stackConfig"]): string {
  switch (config) {
    case "SIVB_STACK":
      return "S-IVB + CSM + LM";
    case "CSM_FREE_TDE":
      return "CSM FREE · TD&E";
    case "CSM_LM_DOCKED":
      return "CSM + LM DOCKED";
  }
}

export function CsmVehicleSection({
  vehicle,
  cislunar,
  lvdc = null,
  mission = null,
  events,
}: CsmVehicleSectionProps) {
  const explain = useExplain();
  const { mass, rcsJets } = vehicle;
  const inMoonSoi = cislunar.dominantBody === "MOON";
  const bodyGravity = inMoonSoi ? MOON_BODY.surfaceGravityMps2 : EARTH_BODY.surfaceGravityMps2;
  const propulsion = resolveActivePropulsion(vehicle, null, bodyGravity, cislunar);

  const isSivb = cislunar.stackConfig === "SIVB_STACK";
  const csmComputerLabel =
    lvdc?.authority === "CMC_BACKUP"
      ? "CMC BACKUP"
      : lvdc?.authority === "LVDC_PRIMARY" || (lvdc === null && isSivb)
        ? "LVDC (S-IVB TLI)"
        : "CMC COLOSSUS";
  const csmComputerTone =
    lvdc?.authority === "CMC_BACKUP"
      ? "amber"
      : lvdc?.authority === "LVDC_PRIMARY" || (lvdc === null && isSivb)
        ? "cyan"
        : "emerald";
  const activeEngineTitle = isSivb ? "S-IVB J-2 (TLI)" : "AJ10-137 SPS";
  const gimbalMaxDeg =
    (isSivb ? SIVB_TLI_SPEC.gimbalMaxRad : CSM_SPEC.spsGimbalMaxRad) * RAD_TO_DEG;
  const gimbalPitchDeg = safeFinite(cislunar.gimbalPitchRad, 0) * RAD_TO_DEG;
  const gimbalYawDeg = safeFinite(cislunar.gimbalYawRad, 0) * RAD_TO_DEG;
  const thrustActive = cislunar.engineIgnited && propulsion.thrustN > 50;

  const s4bPct =
    cislunar.s4bPropellantInitialKg > 0
      ? Math.max(
          0,
          Math.min(100, (cislunar.s4bPropellantKg / cislunar.s4bPropellantInitialKg) * 100)
        )
      : 0;
  const spsPct =
    cislunar.spsPropellantInitialKg > 0
      ? Math.max(
          0,
          Math.min(100, (cislunar.spsPropellantKg / cislunar.spsPropellantInitialKg) * 100)
        )
      : 0;
  const smRcsPct = Math.max(
    0,
    Math.min(100, (cislunar.smRcsPropellantKg / CSM_SPEC.smRcsPropellantInitialKg) * 100)
  );
  const showS4bBar = isSivb || cislunar.s4bPropellantKg > 0;
  const showDockingRow =
    cislunar.stackConfig === "CSM_FREE_TDE" || (!cislunar.lmDocked && cislunar.dockingRangeM > 0);

  return (
    <div className="obs-inspector-stack" data-testid="vehicle-inspector">
      {/* Stack Config, SOI & LOS Header */}
      <section
        className="obs-subpanel"
        aria-label="CSM-107 Stack Configuration and SOI"
        data-testid="csm-stack-panel"
      >
        <header
          className="obs-subpanel-header"
          {...explain("csm-stack-hdr", () => buildCsmStackPopup(cislunar), "left")}
        >
          <span className="obs-subhead">CSM-107 STACK &amp; SOI</span>
          <span
            className={`obs-micro-tag ${inMoonSoi ? "obs-micro-tag--emerald" : "obs-micro-tag--cyan"}`}
            data-testid="csm-soi-tag"
          >
            {inMoonSoi ? "LUNAR SOI" : "EARTH SOI"}
          </span>
        </header>

        <div className="obs-kv-group">
          <div
            className="obs-kv"
            {...explain("csm-stack-cfg", () => buildCsmStackPopup(cislunar), "left")}
          >
            <span>STACK CONFIG</span>
            <span className="obs-val obs-txt-cyan" data-testid="csm-stack-config">
              {formatStackConfigLabel(cislunar.stackConfig)}
            </span>
          </div>
          <div
            className="obs-kv"
            {...explain(
              "csm-flight-computer",
              () => buildLvdcAuthorityPopup(lvdc, "CISLUNAR_LOI", cislunar),
              "left"
            )}
          >
            <span>FLIGHT COMPUTER</span>
            <span
              className={`obs-pill obs-pill--${csmComputerTone}`}
              data-testid="csm-flight-computer-pill"
            >
              {csmComputerLabel}
            </span>
          </div>
        </div>

        <div
          className="obs-saturn-discrete-strip"
          aria-label="Cislunar Stack and Communications Discretes"
          {...explain("csm-stack-discretes", () => buildCsmStackPopup(cislunar), "left")}
        >
          <span className={`obs-flag ${cislunar.slaPanelsDeployed ? "is-on obs-flag--cyan" : ""}`}>
            {cislunar.slaPanelsDeployed ? "SLA OPEN" : "SLA CLOSED"}
          </span>
          <span
            className={`obs-flag ${cislunar.lmDocked ? "is-on obs-flag--emerald" : "is-on obs-flag--amber"}`}
            data-testid="csm-dock-flag"
          >
            {cislunar.lmDocked ? "LM DOCKED" : "LM UNDOCKED"}
          </span>
          {cislunar.losBehindMoon && (
            <span className="obs-flag is-on obs-flag--crimson" data-testid="csm-los-badge">
              FAR-SIDE LOS
            </span>
          )}
          {cislunar.ptcRollActive && (
            <span className="obs-flag is-on obs-flag--cyan" data-testid="csm-ptc-badge">
              PTC ROLL
            </span>
          )}
          {cislunar.coastIntegratorActive && (
            <span className="obs-flag is-on obs-flag--violet">3-BODY COAST</span>
          )}
        </div>
      </section>

      {/* Earth & Moon 3-Body Astrodynamics */}
      <section
        className="obs-subpanel"
        aria-label="Earth and Moon Astrodynamics"
        data-testid="csm-astro-panel"
      >
        <header
          className="obs-subpanel-header"
          {...explain("csm-astro-hdr", () => buildCsmAstroPopup(cislunar), "left")}
        >
          <span className="obs-subhead">EARTH–MOON ASTRODYNAMICS</span>
          <span className="obs-micro-tag">
            {cislunar.lunarPeriluneAltM !== null
              ? `PERI ${formatDistance(cislunar.lunarPeriluneAltM)}`
              : "3-BODY NAV"}
          </span>
        </header>

        <div
          className="obs-profile-grid"
          {...explain("csm-astro-grid", () => buildCsmAstroPopup(cislunar), "left")}
        >
          <div className="obs-metric-tile" data-testid="csm-earth-dist">
            <span>EARTH DIST</span>
            <strong className="obs-txt-cyan">{formatHudDistance(cislunar.earthDistanceM)}</strong>
          </div>
          <div className="obs-metric-tile" data-testid="csm-earth-alt">
            <span>EARTH ALT</span>
            <strong>{formatHudDistance(cislunar.earthAltitudeM)}</strong>
          </div>
          <div className="obs-metric-tile" data-testid="csm-earth-vel">
            <span>EARTH VEL</span>
            <strong>{formatSpeed(cislunar.earthSpeedMps)}</strong>
          </div>
          <div className="obs-metric-tile" data-testid="csm-moon-dist">
            <span>MOON DIST</span>
            <strong className="obs-txt-emerald">{formatHudDistance(cislunar.moonDistanceM)}</strong>
          </div>
          <div className="obs-metric-tile" data-testid="csm-moon-alt">
            <span>MOON ALT</span>
            <strong>{formatHudDistance(cislunar.moonAltitudeM)}</strong>
          </div>
          <div className="obs-metric-tile" data-testid="csm-moon-vel">
            <span>MOON REL V</span>
            <strong>{formatSpeed(cislunar.moonRelativeSpeedMps)}</strong>
          </div>
        </div>

        <div
          className="obs-kv-group"
          {...explain("csm-astro-peri", () => buildCsmAstroPopup(cislunar), "left")}
        >
          <div className="obs-kv">
            <span>PRED LUNAR PERILUNE</span>
            <span className="obs-val obs-txt-emerald" data-testid="csm-perilune-row">
              {cislunar.lunarPeriluneAltM !== null
                ? `${formatDistance(cislunar.lunarPeriluneAltM)} · ETA ${formatEta(cislunar.timeToPeriluneSec)}`
                : "—"}
            </span>
          </div>
          {showDockingRow && (
            <div className="obs-kv" data-testid="csm-docking-row">
              <span>TD&amp;E DOCKING RNG / VEL</span>
              <span className="obs-val obs-txt-amber">
                {formatDistance(cislunar.dockingRangeM)} · {formatSpeed(cislunar.dockingClosureMps)}
              </span>
            </div>
          )}
        </div>
      </section>

      {/* Active Propulsion (J-2 TLI or AJ10-137 SPS) & TVC Gimbal */}
      <section
        className="obs-subpanel"
        aria-label="Cislunar Main Propulsion and Propellants"
        data-testid="csm-propulsion-panel"
      >
        <header className="obs-subpanel-header">
          <span className="obs-subhead">{activeEngineTitle}</span>
          <span
            className={`obs-flag ${thrustActive ? "is-on obs-flag--amber" : ""}`}
            data-testid="csm-engine-status-flag"
          >
            {propulsion.statusTag}
          </span>
        </header>

        <div className="obs-mass-split">
          <div
            className="obs-kv-group"
            {...explain(
              "csm-prop-metrics",
              () => buildCsmPropulsionPopup("METRICS", vehicle, cislunar),
              "left"
            )}
          >
            <div className="obs-kv">
              <span>THRUST</span>
              <span className="obs-val obs-txt-amber">{formatThrust(propulsion.thrustN)}</span>
            </div>
            <div className="obs-kv">
              <span>VAC Isp</span>
              <span className="obs-val">{propulsion.ispSec.toFixed(1)} s</span>
            </div>
            <div className="obs-kv">
              <span>VGO REM</span>
              <span className="obs-val obs-txt-cyan">
                {safeFinite(cislunar.vgoMps, 0).toFixed(1)} m/s
              </span>
            </div>
            <div className="obs-kv">
              <span>BURN TIME</span>
              <span className="obs-val">
                {safeFinite(cislunar.burnDurationSec, 0).toFixed(1)} s
              </span>
            </div>
            <div className="obs-kv">
              <span>GIMBAL P/Y</span>
              <span className="obs-val obs-txt-violet">
                {formatSigned(gimbalPitchDeg, 2)}° / {formatSigned(gimbalYawDeg, 2)}°
              </span>
            </div>
            <div className="obs-kv">
              <span>STACK MASS</span>
              <span className="obs-val">{formatMass(mass.totalMassKg)}</span>
            </div>
          </div>

          <GimbalCrosshairSvg
            title={`TVC ±${gimbalMaxDeg.toFixed(1)}°`}
            ariaLabel={`${activeEngineTitle} TVC Gimbal Crosshair`}
            xDeg={gimbalYawDeg}
            yDeg={gimbalPitchDeg}
            maxDeg={gimbalMaxDeg}
            showRadiusCircle
            showVectorLine
            footerText={`${formatSigned(gimbalPitchDeg, 1)}°,${formatSigned(gimbalYawDeg, 1)}°`}
            testId="csm-tvc-crosshair"
            explainProps={explain(
              "csm-tvc-gimbal",
              () => buildCsmPropulsionPopup("GIMBAL", vehicle, cislunar),
              "left"
            )}
          />
        </div>

        {/* Propellant Reserves */}
        <div
          {...explain(
            "csm-prop-bars",
            () => buildCsmPropulsionPopup("PROPELLANT", vehicle, cislunar),
            "left"
          )}
        >
          {showS4bBar && (
            <div className="obs-exec-bar-row" data-testid="csm-s4b-prop-bar">
              <span className="obs-micro-label">S-IVB TLI</span>
              <div className="obs-meter">
                <div
                  className={`obs-meter-fill ${
                    s4bPct < 10
                      ? "obs-meter-fill--crimson"
                      : s4bPct < 25
                        ? "obs-meter-fill--amber"
                        : "obs-meter-fill--emerald"
                  }`}
                  style={{ width: `${s4bPct.toFixed(1)}%` }}
                />
              </div>
              <span className="obs-mono-val">{s4bPct.toFixed(1)}%</span>
            </div>
          )}

          <div className="obs-exec-bar-row" data-testid="csm-sps-prop-bar">
            <span className="obs-micro-label">CSM SPS</span>
            <div className="obs-meter">
              <div
                className={`obs-meter-fill ${
                  spsPct < 10
                    ? "obs-meter-fill--crimson"
                    : spsPct < 25
                      ? "obs-meter-fill--amber"
                      : "obs-meter-fill--emerald"
                }`}
                style={{ width: `${spsPct.toFixed(1)}%` }}
              />
            </div>
            <span className="obs-mono-val">{spsPct.toFixed(1)}%</span>
          </div>

          <div className="obs-exec-bar-row" data-testid="csm-rcs-prop-bar">
            <span className="obs-micro-label">SM RCS</span>
            <div className="obs-meter">
              <div
                className="obs-meter-fill obs-meter-fill--cyan"
                style={{ width: `${smRcsPct.toFixed(1)}%` }}
              />
            </div>
            <span className="obs-mono-val">{formatMass(cislunar.smRcsPropellantKg)}</span>
          </div>
        </div>
      </section>

      {/* 16-Jet Service Module RCS Matrix */}
      <section
        className="obs-subpanel"
        aria-label="16-Jet Service Module RCS"
        data-testid="csm-rcs-panel"
      >
        <header className="obs-subpanel-header">
          <span className="obs-subhead">16-JET SM RCS (4 QUADS)</span>
          <span className="obs-micro-tag">{formatMass(cislunar.smRcsPropellantKg)}</span>
        </header>

        <div className="obs-rcs-quads" aria-label="16-Jet SM RCS Quads">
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
                      {...explain(`csm-jet-${jet.id}`, () => buildCsmRcsJetPopup(jet), "left")}
                    >
                      <span className="obs-rcs-jet-id">{jet.id.replace(/^(?:SM-)?Q\d-/, "")}</span>
                      <span className="obs-rcs-jet-pulses">{jet.pulseCount}</span>
                    </div>
                  ))}
                </div>
              </div>
            );
          })}
        </div>
      </section>

      {mission && <MissionContinuitySection mission={mission} cislunar={cislunar} />}

      <MissionEventLog events={events} />
    </div>
  );
}
