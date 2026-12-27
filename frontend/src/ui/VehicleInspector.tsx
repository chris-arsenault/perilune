import {
  DPS_GIMBAL_MAX_RAD,
  MAX_STRUT_COMPRESSION_M,
  RAD_TO_DEG,
  SLOSH_MAX_ANGLE_RAD,
  type MissionEvent,
  type RcsQuadId,
  type VehicleState6Dof,
} from "../contracts";
import {
  formatDistance,
  formatMet,
  formatSigned,
  formatSpeed,
  formatTouchdownStatus,
  safeFinite,
} from "./format";
import { useExplain } from "./observatoryPopupContext";
import {
  buildEventLogPopup,
  buildLandingLegPopup,
  buildMassPropPopup,
  buildProfileTilePopup,
  buildPropulsionPopup,
} from "./popupContentInspectors";

export interface VehicleInspectorProps {
  vehicle: VehicleState6Dof | null;
  events: readonly MissionEvent[];
}

const GIMBAL_MAX_DEG = DPS_GIMBAL_MAX_RAD * RAD_TO_DEG;
const SLOSH_MAX_DEG = SLOSH_MAX_ANGLE_RAD * RAD_TO_DEG;

export function VehicleInspector({ vehicle, events }: VehicleInspectorProps) {
  const explain = useExplain();
  if (!vehicle) {
    return (
      <div className="obs-empty-state">
        <span>AWAITING 6-DOF VEHICLE TELEMETRY...</span>
      </div>
    );
  }

  const { mass, propellant, dps, rcsJets, legs } = vehicle;
  const dpsPct = Math.max(0, Math.min(100, safeFinite(propellant.dpsPropellantPct, 0)));
  const rcsPct =
    propellant.rcsPropellantInitialKg > 0
      ? Math.max(
          0,
          Math.min(100, (propellant.rcsPropellantKg / propellant.rcsPropellantInitialKg) * 100)
        )
      : 0;

  // 2-axis slosh vector reticle coords (center 36, 36; radius 28)
  const sloshXDeg = safeFinite(propellant.sloshAngleRad[0], 0) * RAD_TO_DEG;
  const sloshYDeg = safeFinite(propellant.sloshAngleRad[1], 0) * RAD_TO_DEG;
  const sloshPx = 36 + Math.max(-1, Math.min(1, sloshXDeg / SLOSH_MAX_DEG)) * 26;
  const sloshPy = 36 - Math.max(-1, Math.min(1, sloshYDeg / SLOSH_MAX_DEG)) * 26;

  // 2D DPS trim gimbal crosshair coords (center 36, 36; radius 28 for +/-6 deg)
  const gimPitchDeg = safeFinite(dps.gimbalPitchRad, 0) * RAD_TO_DEG;
  const gimRollDeg = safeFinite(dps.gimbalRollRad, 0) * RAD_TO_DEG;
  const gimPitchCmdDeg = safeFinite(dps.gimbalPitchCmdRad, 0) * RAD_TO_DEG;
  const gimRollCmdDeg = safeFinite(dps.gimbalRollCmdRad, 0) * RAD_TO_DEG;

  const gimActX = 36 + Math.max(-1, Math.min(1, gimRollDeg / GIMBAL_MAX_DEG)) * 26;
  const gimActY = 36 - Math.max(-1, Math.min(1, gimPitchDeg / GIMBAL_MAX_DEG)) * 26;
  const gimCmdX = 36 + Math.max(-1, Math.min(1, gimRollCmdDeg / GIMBAL_MAX_DEG)) * 26;
  const gimCmdY = 36 - Math.max(-1, Math.min(1, gimPitchCmdDeg / GIMBAL_MAX_DEG)) * 26;

  const quads: readonly RcsQuadId[] = [1, 2, 3, 4];

  return (
    <div className="obs-inspector-stack" data-testid="vehicle-inspector">
      {/* Flight Profile Readouts */}
      <section className="obs-subpanel" aria-label="6-DOF Flight Profile">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">FLIGHT PROFILE</span>
          <span className="obs-micro-tag obs-micro-tag--cyan">
            {formatTouchdownStatus(vehicle.touchdownStatus)}
          </span>
        </header>

        <div className="obs-profile-grid">
          <div
            className="obs-metric-tile"
            {...explain("prof-alt", () => buildProfileTilePopup("ALT", vehicle), "left")}
          >
            <span>ALTITUDE AGL</span>
            <strong className="obs-txt-cyan">{formatDistance(vehicle.altitudeM)}</strong>
          </div>
          <div
            className="obs-metric-tile"
            {...explain("prof-vv", () => buildProfileTilePopup("VV", vehicle), "left")}
          >
            <span>VERT SPEED</span>
            <strong
              className={
                vehicle.verticalSpeedMps < -3
                  ? "obs-txt-amber"
                  : vehicle.verticalSpeedMps < -0.1
                    ? "obs-txt-primary"
                    : "obs-txt-emerald"
              }
            >
              {formatSpeed(vehicle.verticalSpeedMps, true)}
            </strong>
          </div>
          <div
            className="obs-metric-tile"
            {...explain("prof-vh", () => buildProfileTilePopup("VH", vehicle), "left")}
          >
            <span>HORIZ SPEED</span>
            <strong>{formatSpeed(vehicle.horizontalSpeedMps)}</strong>
          </div>
          <div
            className="obs-metric-tile"
            {...explain("prof-slant", () => buildProfileTilePopup("SLANT", vehicle), "left")}
          >
            <span>SLANT RANGE</span>
            <strong>{formatDistance(vehicle.slantRangeToTargetM)}</strong>
          </div>
          <div
            className="obs-metric-tile"
            {...explain("prof-down", () => buildProfileTilePopup("DOWN", vehicle), "left")}
          >
            <span>DOWNRANGE</span>
            <strong>{formatDistance(vehicle.downrangeToTargetM)}</strong>
          </div>
          <div
            className="obs-metric-tile"
            {...explain("prof-cross", () => buildProfileTilePopup("CROSS", vehicle), "left")}
          >
            <span>CROSSRANGE</span>
            <strong>{formatDistance(vehicle.crossrangeToTargetM)}</strong>
          </div>
        </div>

        <div
          className={`obs-td-summary ${
            vehicle.touchdownVerticalSpeedMps !== null ||
            vehicle.touchdownHorizontalSpeedMps !== null ||
            vehicle.touchdownTiltDeg !== null
              ? "is-recorded"
              : "is-pending"
          }`}
          aria-label="Touchdown Metrics"
          {...explain("prof-td", () => buildProfileTilePopup("TD_SUMMARY", vehicle), "left")}
        >
          <span className="obs-micro-label">TOUCHDOWN</span>
          <span>
            Vv{" "}
            <strong>
              {vehicle.touchdownVerticalSpeedMps !== null
                ? formatSpeed(vehicle.touchdownVerticalSpeedMps, true)
                : "—"}
            </strong>
          </span>
          <span>
            Vh{" "}
            <strong>
              {vehicle.touchdownHorizontalSpeedMps !== null
                ? formatSpeed(vehicle.touchdownHorizontalSpeedMps)
                : "—"}
            </strong>
          </span>
          <span>
            TILT{" "}
            <strong>
              {vehicle.touchdownTiltDeg !== null ? `${vehicle.touchdownTiltDeg.toFixed(1)}°` : "—"}
            </strong>
          </span>
        </div>
      </section>

      {/* Mass, Propellant, CG, Inertia Tensor & Slosh Vector */}
      <section className="obs-subpanel" aria-label="Mass, Propellant, CG and Inertia Tensor">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">MASS, CG &amp; INERTIA TENSOR</span>
          {propellant.lowLevelLight ? (
            <span className="obs-alarm-badge">LOW LEVEL</span>
          ) : (
            <span className="obs-micro-tag">
              HOVER {safeFinite(propellant.hoverSecondsRemaining, 0).toFixed(0)}s
            </span>
          )}
        </header>

        <div
          className="obs-exec-bar-row"
          {...explain("mass-dps-prop", () => buildMassPropPopup("DPS_PROP", vehicle), "left")}
        >
          <span className="obs-micro-label">DPS PROP</span>
          <div className="obs-meter">
            <div
              className={`obs-meter-fill ${
                propellant.lowLevelLight
                  ? "obs-meter-fill--crimson"
                  : dpsPct < 20
                    ? "obs-meter-fill--amber"
                    : "obs-meter-fill--emerald"
              }`}
              style={{ width: `${dpsPct.toFixed(1)}%` }}
            />
          </div>
          <span className="obs-mono-val">{dpsPct.toFixed(1)}%</span>
        </div>

        <div
          className="obs-exec-bar-row"
          {...explain("mass-rcs-prop", () => buildMassPropPopup("RCS_PROP", vehicle), "left")}
        >
          <span className="obs-micro-label">RCS PROP</span>
          <div className="obs-meter">
            <div
              className="obs-meter-fill obs-meter-fill--cyan"
              style={{ width: `${rcsPct.toFixed(1)}%` }}
            />
          </div>
          <span className="obs-mono-val">{propellant.rcsPropellantKg.toFixed(1)} kg</span>
        </div>

        <div className="obs-mass-split">
          <div
            className="obs-kv-group"
            {...explain("mass-cg", () => buildMassPropPopup("MASS_CG", vehicle), "left")}
          >
            <div className="obs-kv">
              <span>TOTAL MASS</span>
              <span className="obs-val">{mass.totalMassKg.toFixed(1)} kg</span>
            </div>
            <div className="obs-kv">
              <span>DRY MASS</span>
              <span className="obs-val">{mass.dryMassKg.toFixed(1)} kg</span>
            </div>
            <div className="obs-kv">
              <span>DPS REM</span>
              <span className="obs-val">{propellant.dpsPropellantTotalKg.toFixed(1)} kg</span>
            </div>
            <div className="obs-kv">
              <span>CG (B) m</span>
              <span className="obs-val obs-txt-cyan">
                [{formatSigned(mass.cgBodyM[0], 3)}, {formatSigned(mass.cgBodyM[1], 3)},{" "}
                {formatSigned(mass.cgBodyM[2], 3)}]
              </span>
            </div>
            <div className="obs-kv">
              <span>Ixx / Iyy / Izz</span>
              <span className="obs-val">
                {mass.inertiaDiagKgM2[0].toFixed(0)} / {mass.inertiaDiagKgM2[1].toFixed(0)} /{" "}
                {mass.inertiaDiagKgM2[2].toFixed(0)}
              </span>
            </div>
            <div className="obs-kv">
              <span>Ixy / Ixz / Iyz</span>
              <span className="obs-val obs-txt-dim">
                {formatSigned(mass.inertiaProductsKgM2[0], 0)} /{" "}
                {formatSigned(mass.inertiaProductsKgM2[1], 0)} /{" "}
                {formatSigned(mass.inertiaProductsKgM2[2], 0)}
              </span>
            </div>
          </div>

          {/* Live 2-Axis Propellant Slosh Indicator */}
          <div
            className="obs-reticle-box"
            {...explain("mass-slosh", () => buildMassPropPopup("SLOSH", vehicle), "left")}
          >
            <span className="obs-micro-label">SLOSH</span>
            <svg
              viewBox="0 0 72 72"
              className="obs-mini-svg"
              role="img"
              aria-label="Propellant Slosh Vector"
            >
              <circle cx="36" cy="36" r="28" fill="#04070d" stroke="#1e2d45" strokeWidth="1" />
              <circle cx="36" cy="36" r="14" fill="none" stroke="#1a263b" strokeWidth="0.7" />
              <line x1="8" y1="36" x2="64" y2="36" stroke="#1e2d45" strokeWidth="0.7" />
              <line x1="36" y1="8" x2="36" y2="64" stroke="#1e2d45" strokeWidth="0.7" />
              <line
                x1="36"
                y1="36"
                x2={sloshPx.toFixed(1)}
                y2={sloshPy.toFixed(1)}
                stroke="#ff9e2c"
                strokeWidth="1.4"
              />
              <circle cx={sloshPx.toFixed(1)} cy={sloshPy.toFixed(1)} r="3" fill="#ff9e2c" />
            </svg>
            <span className="obs-mono-tiny">
              {formatSigned(sloshXDeg, 1)}°,{formatSigned(sloshYDeg, 1)}°
            </span>
          </div>
        </div>
      </section>

      {/* DPS Propulsion, Trim Gimbal & 16-Jet RCS Schematic */}
      <section className="obs-subpanel" aria-label="DPS Propulsion and 16-Jet RCS Schematic">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">DPS &amp; 16-JET RCS</span>
          <div className="obs-flag-strip">
            <span className={`obs-flag ${dps.armed ? "is-on obs-flag--cyan" : ""}`}>ARM</span>
            <span className={`obs-flag ${dps.ignited ? "is-on obs-flag--amber" : ""}`}>
              {dps.ignited ? "IGNITED" : "CUTOFF"}
            </span>
          </div>
        </header>

        <div className="obs-mass-split">
          <div
            className="obs-kv-group"
            {...explain("dps-metrics", () => buildPropulsionPopup("DPS_METRICS", vehicle), "left")}
          >
            <div className="obs-kv">
              <span>THRUST</span>
              <span className="obs-val obs-txt-amber">{(dps.thrustN / 1000).toFixed(2)} kN</span>
            </div>
            <div className="obs-kv">
              <span>MASS FLOW</span>
              <span className="obs-val">{dps.massFlowKgPerSec.toFixed(2)} kg/s</span>
            </div>
            <div className="obs-kv">
              <span>VAC Isp</span>
              <span className="obs-val">{dps.ispSec.toFixed(1)} s</span>
            </div>
            <div className="obs-kv">
              <span>CHAMBER T</span>
              <span className="obs-val">{dps.chamberTempK.toFixed(0)} K</span>
            </div>
            <div className="obs-kv">
              <span>GIMBAL P/R</span>
              <span className="obs-val obs-txt-violet">
                {formatSigned(gimPitchDeg, 2)}° / {formatSigned(gimRollDeg, 2)}°
              </span>
            </div>
          </div>

          {/* 2D DPS Trim Gimbal Crosshair (+/-6 deg) */}
          <div
            className="obs-reticle-box"
            {...explain("dps-gimbal", () => buildPropulsionPopup("TRIM_GIMBAL", vehicle), "left")}
          >
            <span className="obs-micro-label">TRIM ±6°</span>
            <svg
              viewBox="0 0 72 72"
              className="obs-mini-svg"
              role="img"
              aria-label="DPS Trim Gimbal Crosshair"
            >
              <rect
                x="8"
                y="8"
                width="56"
                height="56"
                fill="#04070d"
                stroke="#1e2d45"
                strokeWidth="1"
              />
              <line x1="8" y1="36" x2="64" y2="36" stroke="#1e2d45" strokeWidth="0.7" />
              <line x1="36" y1="8" x2="36" y2="64" stroke="#1e2d45" strokeWidth="0.7" />
              {/* Commanded target box */}
              <rect
                x={(gimCmdX - 3.5).toFixed(1)}
                y={(gimCmdY - 3.5).toFixed(1)}
                width="7"
                height="7"
                fill="none"
                stroke="#38e8ff"
                strokeWidth="1"
              />
              {/* Actual nozzle vector */}
              <circle cx={gimActX.toFixed(1)} cy={gimActY.toFixed(1)} r="2.8" fill="#ff9e2c" />
            </svg>
            <span className="obs-mono-tiny">CMD {formatSigned(gimPitchCmdDeg, 1)}°</span>
          </div>
        </div>

        {/* 16-Jet RCS 4-Quad Schematic */}
        <div className="obs-rcs-quads" aria-label="16-Jet RCS Quads">
          {quads.map((quadId) => {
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

      {/* 4-Leg Landing Gear Schematic */}
      <section className="obs-subpanel" aria-label="4-Leg Landing Gear Status">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">LANDING GEAR (4 LEGS)</span>
          <span className="obs-micro-tag">1.7m PROBES</span>
        </header>

        <div className="obs-leg-grid">
          {legs.map((leg) => {
            const compPct = Math.max(
              0,
              Math.min(100, (safeFinite(leg.strutCompressionM, 0) / MAX_STRUT_COMPRESSION_M) * 100)
            );
            return (
              <div
                key={leg.id}
                className={`obs-leg-card ${leg.footpadContact ? "is-pad" : leg.probeContact ? "is-probe" : ""}`}
                {...explain(`leg-${leg.id}`, () => buildLandingLegPopup(leg), "left")}
              >
                <div className="obs-leg-head">
                  <strong>{leg.label}</strong>
                  <div className="obs-leg-badges">
                    <span className={`obs-leg-dot ${leg.probeContact ? "obs-leg-dot--cyan" : ""}`}>
                      PRB
                    </span>
                    <span
                      className={`obs-leg-dot ${leg.footpadContact ? "obs-leg-dot--emerald" : ""}`}
                    >
                      PAD
                    </span>
                  </div>
                </div>
                <div className="obs-meter obs-meter--thin">
                  <div
                    className={`obs-meter-fill ${compPct > 70 ? "obs-meter-fill--crimson" : "obs-meter-fill--amber"}`}
                    style={{ width: `${compPct.toFixed(0)}%` }}
                  />
                </div>
                <div className="obs-leg-meta">
                  <span>STRK {(leg.strutCompressionM * 100).toFixed(0)} cm</span>
                  <span>{(leg.normalForceN / 1000).toFixed(1)} kN</span>
                </div>
                <div className="obs-leg-meta obs-txt-muted">
                  <span>CLR {formatDistance(leg.groundClearanceM)}</span>
                </div>
              </div>
            );
          })}
        </div>
      </section>

      {/* Mission Event Log */}
      <section className="obs-subpanel" aria-label="Mission Event Log">
        <header
          className="obs-subpanel-header"
          {...explain("event-log-hdr", () => buildEventLogPopup(events.length), "left")}
        >
          <span className="obs-subhead">MISSION EVENT LOG</span>
          <span className="obs-micro-tag">{events.length} EVT</span>
        </header>

        <div className="obs-event-log">
          {events.length === 0 ? (
            <div className="obs-table-empty">NO MISSION EVENTS RECORDED</div>
          ) : (
            [...events].reverse().map((ev) => (
              <div key={ev.id} className={`obs-event-row obs-event-row--${ev.severity}`}>
                <div className="obs-event-top">
                  <span className="obs-event-time">{formatMet(ev.missionTimeSec)}</span>
                  <span className="obs-event-kind">{ev.kind}</span>
                  <strong className="obs-event-title">{ev.title}</strong>
                </div>
                <div className="obs-event-detail">{ev.detail}</div>
              </div>
            ))
          )}
        </div>
      </section>
    </div>
  );
}
