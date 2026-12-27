import {
  DPS_GIMBAL_MAX_RAD,
  MAX_STRUT_COMPRESSION_M,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SLOSH_MAX_ANGLE_RAD,
  type LaunchVehicleTelemetry,
  type MissionEvent,
  type RcsQuadId,
  type SaturnVStageIndex,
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
  buildSaturnAeroPopup,
  buildSaturnMassPopup,
  buildSaturnStagingPopup,
  buildSaturnTvcPopup,
} from "./popupContentInspectors";

export interface VehicleInspectorProps {
  vehicle: VehicleState6Dof | null;
  events: readonly MissionEvent[];
  launch?: LaunchVehicleTelemetry | null;
}

const GIMBAL_MAX_DEG = DPS_GIMBAL_MAX_RAD * RAD_TO_DEG;
const SLOSH_MAX_DEG = SLOSH_MAX_ANGLE_RAD * RAD_TO_DEG;

const SATURN_STAGE_STEPS: readonly {
  index: SaturnVStageIndex;
  name: string;
  engines: string;
}[] = [
  { index: 1, name: "S-IC", engines: "5×F-1" },
  { index: 2, name: "S-II", engines: "5×J-2" },
  { index: 3, name: "S-IVB", engines: "1×J-2" },
  { index: 4, name: "ORBIT", engines: "SECO-1" },
];

function formatSaturnThrust(thrustN: number): string {
  const kn = Math.max(0, safeFinite(thrustN, 0)) / 1000;
  if (kn >= 1_000) {
    const mn = kn / 1000;
    return `${mn.toFixed(mn >= 10 ? 1 : 2)} MN`;
  }
  return `${kn.toFixed(1)} kN`;
}

function formatSaturnMass(massKg: number): string {
  const kg = Math.max(0, safeFinite(massKg, 0));
  if (kg >= 100_000) {
    return `${(kg / 1000).toFixed(1)} t`;
  }
  return `${kg.toFixed(0)} kg`;
}

export function VehicleInspector({ vehicle, events, launch = null }: VehicleInspectorProps) {
  const explain = useExplain();
  if (!vehicle) {
    return (
      <div className="obs-empty-state">
        <span>AWAITING 6-DOF VEHICLE TELEMETRY...</span>
      </div>
    );
  }

  if (launch) {
    const { mass } = vehicle;
    const { aero } = launch;
    const stagePropPct = Math.max(0, Math.min(100, safeFinite(launch.stagePropellantPct, 0)));
    const qKpa = safeFinite(aero.dynamicPressurePa, 0) / 1000;
    const maxQKpa = safeFinite(aero.maxQPa, 0) / 1000;
    const highQ = qKpa > 25;
    const windSpeedMps = Math.hypot(
      safeFinite(aero.windSpeedEnuMps[0], 0),
      safeFinite(aero.windSpeedEnuMps[1], 0),
      safeFinite(aero.windSpeedEnuMps[2], 0)
    );
    const txKnM = safeFinite(aero.aeroAsymmetryTorqueBodyNm[0], 0) / 1000;
    const tyKnM = safeFinite(aero.aeroAsymmetryTorqueBodyNm[1], 0) / 1000;
    const tzKnM = safeFinite(aero.aeroAsymmetryTorqueBodyNm[2], 0) / 1000;

    const stageSpec =
      launch.activeStage <= 3 ? SATURN_V_STAGES[launch.activeStage - 1] : SATURN_V_STAGES[2];
    const tvcMaxDeg = stageSpec.gimbalMaxRad * RAD_TO_DEG;
    const tvcPitchDeg = safeFinite(launch.gimbalPitchRad, 0) * RAD_TO_DEG;
    const tvcYawDeg = safeFinite(launch.gimbalYawRad, 0) * RAD_TO_DEG;
    const tvcX = 36 + Math.max(-1, Math.min(1, tvcYawDeg / tvcMaxDeg)) * 26;
    const tvcY = 36 - Math.max(-1, Math.min(1, tvcPitchDeg / tvcMaxDeg)) * 26;
    const thrustActive = launch.engineThrustN > 500;
    const engineStatusTag = thrustActive
      ? `${launch.stageName} BURN`
      : launch.activeStage === 4
        ? "SECO-1"
        : launch.activeStage === 1 && !launch.holdDownReleased
          ? "PAD IDLE"
          : "COAST";

    return (
      <div className="obs-inspector-stack" data-testid="vehicle-inspector">
        {/* Saturn V 3-Stage Staging & Stack Configuration */}
        <section
          className="obs-subpanel"
          aria-label="Saturn V Staging and Configuration"
          data-testid="saturn-staging-panel"
        >
          <header
            className="obs-subpanel-header"
            {...explain("saturn-staging", () => buildSaturnStagingPopup(launch), "left")}
          >
            <span className="obs-subhead">SATURN V STAGING</span>
            <span
              className={`obs-micro-tag ${launch.activeStage === 4 ? "obs-micro-tag--emerald" : "obs-micro-tag--amber"}`}
            >
              {launch.stageName} · {launch.enginesActive}/{launch.enginesTotal}
            </span>
          </header>

          <div
            className="obs-saturn-stage-strip"
            role="list"
            aria-label="Saturn V Stage Sequence"
            {...explain("saturn-stage-strip", () => buildSaturnStagingPopup(launch), "left")}
          >
            {SATURN_STAGE_STEPS.map((step) => {
              const isCurrent = launch.activeStage === step.index;
              const isSpent = launch.activeStage > step.index;
              return (
                <div
                  key={step.name}
                  role="listitem"
                  className={`obs-saturn-stage-cell ${
                    isCurrent
                      ? step.index === 4
                        ? "is-orbit"
                        : "is-active"
                      : isSpent
                        ? "is-spent"
                        : ""
                  }`}
                  data-testid={`saturn-stage-${step.name}`}
                >
                  <strong className="obs-saturn-stage-name">{step.name}</strong>
                  <span className="obs-saturn-stage-eng">{step.engines}</span>
                </div>
              );
            })}
          </div>

          <div
            className="obs-saturn-discrete-strip"
            aria-label="Staging and Pad Discretes"
            {...explain("saturn-discretes", () => buildSaturnStagingPopup(launch), "left")}
          >
            <span
              className={`obs-flag ${launch.holdDownReleased ? "is-on obs-flag--emerald" : "is-on obs-flag--amber"}`}
            >
              {launch.holdDownReleased ? "HOLD-DOWN REL" : "HOLD-DOWN"}
            </span>
            <span className={`obs-flag ${launch.towerCleared ? "is-on obs-flag--cyan" : ""}`}>
              {launch.towerCleared ? "TOWER CLEAR" : "ON PAD"}
            </span>
            <span
              className={`obs-flag ${launch.centerEngineCutoff ? "is-on obs-flag--amber" : ""}`}
            >
              {launch.centerEngineCutoff ? "CECO" : "ALL ENG"}
            </span>
            <span className={`obs-flag ${launch.interstageAttached ? "is-on obs-flag--cyan" : ""}`}>
              INTERSTAGE {launch.interstageAttached ? "ATT" : "JETT"}
            </span>
            <span className={`obs-flag ${launch.lesAttached ? "is-on obs-flag--cyan" : ""}`}>
              LES {launch.lesAttached ? "ATT" : "JETT"}
            </span>
          </div>

          <div
            className="obs-exec-bar-row"
            {...explain("saturn-stage-prop", () => buildSaturnTvcPopup("METRICS", launch), "left")}
          >
            <span className="obs-micro-label">STAGE PROP</span>
            <div className="obs-meter">
              <div
                className={`obs-meter-fill ${
                  launch.activeStage < 4 && stagePropPct < 8
                    ? "obs-meter-fill--crimson"
                    : launch.activeStage < 4 && stagePropPct < 20
                      ? "obs-meter-fill--amber"
                      : "obs-meter-fill--emerald"
                }`}
                style={{ width: `${stagePropPct.toFixed(1)}%` }}
              />
            </div>
            <span className="obs-mono-val">{stagePropPct.toFixed(1)}%</span>
          </div>
        </section>

        {/* Aerodynamics & Max-Q Block */}
        <section
          className="obs-subpanel"
          aria-label="Saturn V Aerodynamics and Max-Q"
          data-testid="saturn-aero-panel"
        >
          <header
            className="obs-subpanel-header"
            {...explain("saturn-aero-hdr", () => buildSaturnAeroPopup("MAX_Q", launch), "left")}
          >
            <span className="obs-subhead">AERODYNAMICS &amp; MAX-Q</span>
            <span
              className={`obs-micro-tag ${highQ ? "obs-micro-tag--amber" : "obs-micro-tag--cyan"}`}
              data-testid="saturn-maxq-tag"
            >
              MAX-Q {maxQKpa.toFixed(1)} kPa
            </span>
          </header>

          <div className="obs-profile-grid">
            <div
              className="obs-metric-tile"
              data-testid="saturn-mach-tile"
              {...explain("saturn-mach", () => buildSaturnAeroPopup("MAX_Q", launch), "left")}
            >
              <span>MACH</span>
              <strong className="obs-txt-cyan">
                M {safeFinite(aero.machNumber, 0).toFixed(2)}
              </strong>
            </div>
            <div
              className="obs-metric-tile"
              data-testid="saturn-dynpress-tile"
              {...explain("saturn-dynpress", () => buildSaturnAeroPopup("MAX_Q", launch), "left")}
            >
              <span>DYN PRESS (q)</span>
              <strong className={highQ ? "obs-txt-amber" : "obs-txt-primary"}>
                {qKpa.toFixed(2)} kPa
              </strong>
            </div>
            <div
              className="obs-metric-tile"
              {...explain("saturn-axial-g", () => buildSaturnAeroPopup("MAX_Q", launch), "left")}
            >
              <span>AXIAL G</span>
              <strong className={launch.axialGLoad >= 3.5 ? "obs-txt-amber" : "obs-txt-emerald"}>
                {safeFinite(launch.axialGLoad, 0).toFixed(2)} G
              </strong>
            </div>
            <div
              className="obs-metric-tile"
              {...explain("saturn-aoa", () => buildSaturnAeroPopup("INCIDENCE", launch), "left")}
            >
              <span>AoA (α) / β</span>
              <strong>
                {formatSigned(aero.angleOfAttackDeg, 1)}° / {formatSigned(aero.sideslipDeg, 1)}°
              </strong>
            </div>
            <div
              className="obs-metric-tile"
              {...explain("saturn-drag", () => buildSaturnAeroPopup("MAX_Q", launch), "left")}
            >
              <span>DRAG</span>
              <strong>{(safeFinite(aero.dragN, 0) / 1000).toFixed(1)} kN</strong>
            </div>
            <div
              className="obs-metric-tile"
              {...explain("saturn-wind", () => buildSaturnAeroPopup("INCIDENCE", launch), "left")}
            >
              <span>WIND</span>
              <strong>{windSpeedMps.toFixed(1)} m/s</strong>
            </div>
          </div>

          <div
            className="obs-kv-group obs-saturn-asym-box"
            data-testid="saturn-aero-asym"
            {...explain(
              "saturn-asym-torque",
              () => buildSaturnAeroPopup("ASYM_TORQUE", launch),
              "left"
            )}
          >
            <div className="obs-kv">
              <span>AERO ASYM TORQUE</span>
              <span className="obs-val obs-txt-violet">
                [{formatSigned(txKnM, 1)}, {formatSigned(tyKnM, 1)}, {formatSigned(tzKnM, 1)}] kN·m
              </span>
            </div>
            <div className="obs-kv">
              <span>PEAK MAX-Q / NORM F</span>
              <span className="obs-val">
                {maxQKpa.toFixed(1)} kPa · {(safeFinite(aero.normalForceN, 0) / 1000).toFixed(1)} kN
              </span>
            </div>
          </div>
        </section>

        {/* Stage Engine & TVC Gimbal Metrics */}
        <section
          className="obs-subpanel"
          aria-label="Saturn V Stage Propulsion and TVC Gimbal"
          data-testid="saturn-tvc-panel"
        >
          <header className="obs-subpanel-header">
            <span className="obs-subhead">STAGE ENGINE &amp; TVC GIMBAL</span>
            <span
              className={`obs-flag ${
                thrustActive
                  ? "is-on obs-flag--amber"
                  : launch.activeStage === 4
                    ? "is-on obs-flag--emerald"
                    : ""
              }`}
              data-testid="saturn-engine-status-flag"
            >
              {engineStatusTag}
            </span>
          </header>

          <div className="obs-mass-split">
            <div
              className="obs-kv-group"
              {...explain(
                "saturn-tvc-metrics",
                () => buildSaturnTvcPopup("METRICS", launch),
                "left"
              )}
            >
              <div className="obs-kv">
                <span>THRUST</span>
                <span className="obs-val obs-txt-amber">
                  {formatSaturnThrust(launch.engineThrustN)}
                </span>
              </div>
              <div className="obs-kv">
                <span>Isp</span>
                <span className="obs-val">{safeFinite(launch.engineIspSec, 0).toFixed(0)} s</span>
              </div>
              <div className="obs-kv">
                <span>STAGE PROP</span>
                <span className="obs-val obs-txt-emerald">
                  {stagePropPct.toFixed(1)}% ({formatSaturnMass(launch.stagePropellantKg)})
                </span>
              </div>
              <div className="obs-kv">
                <span>GIMBAL P/Y</span>
                <span className="obs-val obs-txt-violet">
                  {formatSigned(tvcPitchDeg, 2)}° / {formatSigned(tvcYawDeg, 2)}°
                </span>
              </div>
              <div className="obs-kv">
                <span>DOWNRANGE / AZM</span>
                <span className="obs-val obs-txt-cyan">
                  {formatDistance(launch.downrangeM)} · {Math.round(launch.launchAzimuthDeg)}°
                </span>
              </div>
            </div>

            {/* 2D Saturn V TVC Gimbal Crosshair */}
            <div
              className="obs-reticle-box"
              data-testid="saturn-tvc-crosshair"
              {...explain("saturn-tvc-gimbal", () => buildSaturnTvcPopup("GIMBAL", launch), "left")}
            >
              <span className="obs-micro-label">TVC ±{tvcMaxDeg.toFixed(1)}°</span>
              <svg
                viewBox="0 0 72 72"
                className="obs-mini-svg"
                role="img"
                aria-label="Saturn V TVC Gimbal Crosshair"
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
                <circle cx="36" cy="36" r="26" fill="none" stroke="#1a263b" strokeWidth="0.7" />
                <line x1="8" y1="36" x2="64" y2="36" stroke="#1e2d45" strokeWidth="0.7" />
                <line x1="36" y1="8" x2="36" y2="64" stroke="#1e2d45" strokeWidth="0.7" />
                <line
                  x1="36"
                  y1="36"
                  x2={tvcX.toFixed(1)}
                  y2={tvcY.toFixed(1)}
                  stroke="#a78bfa"
                  strokeWidth="1.2"
                />
                <circle cx={tvcX.toFixed(1)} cy={tvcY.toFixed(1)} r="3" fill="#ff9e2c" />
              </svg>
              <span className="obs-mono-tiny">
                {formatSigned(tvcPitchDeg, 1)}°,{formatSigned(tvcYawDeg, 1)}°
              </span>
            </div>
          </div>
        </section>

        {/* Stack Mass, CG & Inertia Tensor */}
        <section className="obs-subpanel" aria-label="Saturn V Mass, CG and Inertia Tensor">
          <header className="obs-subpanel-header">
            <span className="obs-subhead">STACK MASS, CG &amp; INERTIA</span>
            <span className="obs-micro-tag">{formatSaturnMass(mass.totalMassKg)}</span>
          </header>

          <div
            className="obs-kv-group"
            data-testid="saturn-mass-cg"
            {...explain("saturn-mass-cg", () => buildSaturnMassPopup(vehicle, launch), "left")}
          >
            <div className="obs-kv">
              <span>TOTAL STACK MASS</span>
              <span className="obs-val">{formatSaturnMass(mass.totalMassKg)}</span>
            </div>
            <div className="obs-kv">
              <span>STAGE DRY + UPPER</span>
              <span className="obs-val">{formatSaturnMass(mass.dryMassKg)}</span>
            </div>
            <div className="obs-kv">
              <span>CG (BODY) m</span>
              <span className="obs-val obs-txt-cyan">
                [{formatSigned(mass.cgBodyM[0], 2)}, {formatSigned(mass.cgBodyM[1], 2)},{" "}
                {formatSigned(mass.cgBodyM[2], 2)}]
              </span>
            </div>
            <div className="obs-kv">
              <span>ALT / V↓ / V→</span>
              <span className="obs-val" data-testid="saturn-alt-vel-row">
                {formatDistance(vehicle.altitudeM)} · {formatSpeed(vehicle.verticalSpeedMps, true)}{" "}
                · {formatSpeed(vehicle.horizontalSpeedMps)}
              </span>
            </div>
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
