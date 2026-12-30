import { useId } from "react";
import {
  RAD_TO_DEG,
  type AscentManeuverId,
  type AscentRendezvousTelemetry,
  type CislunarTelemetry,
  type DapAxisPhasePlane,
  type DapPhasePlaneState,
  type KlumppState,
  type LaunchVehicleTelemetry,
  type LvdcSnapshot,
  type MissionContinuityTelemetry,
  type MissionStageId,
  type ReentryTelemetry,
  type ReferenceFrameDescriptor,
  type VehicleState6Dof,
} from "../contracts";
import {
  formatDistance,
  formatGet,
  formatRadAsDeg,
  formatSigned,
  formatSpeed,
  safeFinite,
} from "./format";
import { useExplain } from "./observatoryPopupContext";
import { formatHudDistance } from "./orbitalStats";
import {
  buildAscentRadarTrackPopup,
  buildDapFlagPopup,
  buildKlumppPopup,
  buildLvdcPopup,
  buildMissionHandoffPopup,
  buildMissionManeuverWindowsPopup,
  buildPhasePlanePopup,
  buildRadarBeamPopup,
  buildReentryElsPopup,
  buildReentryThermalPopup,
  buildSensorPopup,
} from "./popupContentInspectors";
import { getStageUiMeta } from "./stageRegistry";

export interface GuidanceInspectorProps {
  dap: DapPhasePlaneState | null;
  klumpp: KlumppState | null;
  vehicle: VehicleState6Dof | null;
  stageId?: MissionStageId;
  frame?: ReferenceFrameDescriptor;
  launch?: LaunchVehicleTelemetry | null;
  cislunar?: CislunarTelemetry | null;
  ascent?: AscentRendezvousTelemetry | null;
  reentry?: ReentryTelemetry | null;
  lvdc?: LvdcSnapshot | null;
  mission?: MissionContinuityTelemetry | null;
}

const PP_W = 120;
const PP_H = 112;
const PP_PAD = 10;

function firingColor(firing: -1 | 0 | 1): string {
  if (firing === -1) {
    return "#38e8ff";
  }
  if (firing === 1) {
    return "#ff9e2c";
  }
  return "#eef4ff";
}

function PhasePlaneChart({ plane }: { plane: DapAxisPhasePlane }) {
  const uid = useId();
  const explain = useExplain();
  const deadband = Math.max(0.05, Math.abs(safeFinite(plane.deadbandDeg, 0.3)));
  const rateLimit = Math.max(0.5, Math.abs(safeFinite(plane.rateLimitDegPerSec, 5)));

  const curE = safeFinite(plane.current.angleErrorDeg, 0);
  const curEdot = safeFinite(plane.current.rateErrorDegPerSec, 0);

  let maxAbsE = Math.max(deadband * 4, Math.abs(curE) * 1.35, 2.0);
  let maxAbsEdot = Math.max(rateLimit * 1.35, Math.abs(curEdot) * 1.35, 3.0);

  for (const pt of plane.trail) {
    maxAbsE = Math.max(maxAbsE, Math.abs(safeFinite(pt.angleErrorDeg, 0)) * 1.15);
    maxAbsEdot = Math.max(maxAbsEdot, Math.abs(safeFinite(pt.rateErrorDegPerSec, 0)) * 1.15);
  }

  const eMax = Math.min(45, Math.max(2, maxAbsE));
  const edotMax = Math.min(45, Math.max(3, maxAbsEdot));

  const plotW = PP_W - PP_PAD * 2;
  const plotH = PP_H - PP_PAD * 2;

  // Unclamped projection (sanity-bounded to +/-10x viewport) so <clipPath> clips
  // parabolic switching curves & trails at true boundary intersections without vertical walls.
  const toXRaw = (e: number): number => {
    const bounded = Math.max(-10 * eMax, Math.min(10 * eMax, safeFinite(e, 0)));
    return PP_PAD + ((bounded + eMax) / (2 * eMax)) * plotW;
  };

  const toYRaw = (edot: number): number => {
    const bounded = Math.max(-10 * edotMax, Math.min(10 * edotMax, safeFinite(edot, 0)));
    return PP_PAD + (1 - (bounded + edotMax) / (2 * edotMax)) * plotH;
  };

  // Clamped projection kept for live operating-point dot so it stays visible at the edge.
  const toX = (e: number): number => {
    const clamped = Math.max(-eMax, Math.min(eMax, safeFinite(e, 0)));
    return PP_PAD + ((clamped + eMax) / (2 * eMax)) * plotW;
  };

  const toY = (edot: number): number => {
    const clamped = Math.max(-edotMax, Math.min(edotMax, safeFinite(edot, 0)));
    return PP_PAD + (1 - (clamped + edotMax) / (2 * edotMax)) * plotH;
  };

  const buildParabolaPath = (signDb: 1 | -1): string => {
    const steps = 24;
    const cmds: string[] = [];
    for (let i = 0; i <= steps; i++) {
      const edot = -edotMax + (i / steps) * (2 * edotMax);
      const eVal =
        signDb * deadband +
        edot * plane.switchLinearSec +
        edot * Math.abs(edot) * plane.switchQuadSec2PerDeg;
      const x = toXRaw(eVal);
      const y = toYRaw(edot);
      cmds.push(`${i === 0 ? "M" : "L"} ${x.toFixed(1)} ${y.toFixed(1)}`);
    }
    return cmds.join(" ");
  };

  const upperCurve = buildParabolaPath(1);
  const lowerCurve = buildParabolaPath(-1);

  const trailPoints = plane.trail
    .map(
      (pt) => `${toXRaw(pt.angleErrorDeg).toFixed(1)},${toYRaw(pt.rateErrorDegPerSec).toFixed(1)}`
    )
    .join(" ");

  const curX = toX(curE);
  const curY = toY(curEdot);
  const dotColor = firingColor(plane.current.firing);
  const clipId = `dap-clip-${plane.axis.toLowerCase()}-${uid}`;

  return (
    <div
      className="obs-pp-card"
      data-testid={`dap-phase-${plane.axis.toLowerCase()}`}
      {...explain(`pp-${plane.axis}`, () => buildPhasePlanePopup(plane), "left")}
    >
      <div className="obs-pp-header">
        <span className="obs-pp-axis">{plane.axis}</span>
        <span
          className={`obs-pp-jet ${
            plane.current.firing === 1
              ? "obs-txt-amber"
              : plane.current.firing === -1
                ? "obs-txt-cyan"
                : "obs-txt-muted"
          }`}
        >
          {plane.current.firing === 1 ? "+JET" : plane.current.firing === -1 ? "−JET" : "COAST"}
        </span>
      </div>

      <svg
        className="obs-pp-svg"
        viewBox={`0 0 ${PP_W} ${PP_H}`}
        role="img"
        aria-label={`${plane.axis} DAP phase-plane portrait`}
      >
        <defs>
          <clipPath id={clipId}>
            <rect x={PP_PAD} y={PP_PAD} width={plotW} height={plotH} />
          </clipPath>
        </defs>

        {/* Plot Frame */}
        <rect
          x={PP_PAD}
          y={PP_PAD}
          width={plotW}
          height={plotH}
          fill="#04070d"
          stroke="#1e2d45"
          strokeWidth="0.9"
        />

        {/* Coordinate Axes */}
        <line
          x1={PP_PAD}
          y1={toY(0).toFixed(1)}
          x2={PP_W - PP_PAD}
          y2={toY(0).toFixed(1)}
          stroke="#263854"
          strokeWidth="0.8"
        />
        <line
          x1={toX(0).toFixed(1)}
          y1={PP_PAD}
          x2={toX(0).toFixed(1)}
          y2={PP_H - PP_PAD}
          stroke="#263854"
          strokeWidth="0.8"
        />

        <g clipPath={`url(#${clipId})`}>
          {/* Dashed Deadband Corridor */}
          <line
            x1={toX(-deadband).toFixed(1)}
            y1={PP_PAD}
            x2={toX(-deadband).toFixed(1)}
            y2={PP_H - PP_PAD}
            stroke="#5c6f8c"
            strokeWidth="0.8"
            strokeDasharray="2.5 2"
          />
          <line
            x1={toX(deadband).toFixed(1)}
            y1={PP_PAD}
            x2={toX(deadband).toFixed(1)}
            y2={PP_H - PP_PAD}
            stroke="#5c6f8c"
            strokeWidth="0.8"
            strokeDasharray="2.5 2"
          />

          {/* Parabolic Switching Curves */}
          <path d={upperCurve} fill="none" stroke="#a78bfa" strokeWidth="1" strokeOpacity="0.72" />
          <path d={lowerCurve} fill="none" stroke="#38e8ff" strokeWidth="1" strokeOpacity="0.72" />

          {/* Fading Trail Polyline */}
          {trailPoints && (
            <polyline
              points={trailPoints}
              fill="none"
              stroke="#eef4ff"
              strokeWidth="1"
              strokeOpacity="0.45"
            />
          )}

          {/* Live Operating Point */}
          <circle
            cx={curX.toFixed(1)}
            cy={curY.toFixed(1)}
            r="5.5"
            fill={dotColor}
            fillOpacity="0.22"
          />
          <circle cx={curX.toFixed(1)} cy={curY.toFixed(1)} r="2.6" fill={dotColor} />
        </g>

        {/* Micro Axis Labels */}
        <text x={PP_W - PP_PAD - 1} y={PP_H - 2} textAnchor="end" fill="#5c6f8c" fontSize="6.5">
          e (±{eMax.toFixed(0)}°)
        </text>
        <text x={PP_PAD + 1} y={8} fill="#5c6f8c" fontSize="6.5">
          ė (±{edotMax.toFixed(0)}°/s)
        </text>
      </svg>

      <div className="obs-pp-footer">
        <span>e {formatSigned(curE, 2)}°</span>
        <span>ė {formatSigned(curEdot, 2)}°/s</span>
      </div>
    </div>
  );
}

function formatPeriluneEta(seconds: number | null): string {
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

function formatAscentProgramTitle(program: number, activeManeuver?: AscentManeuverId): string {
  switch (program) {
    case 12:
      return "P12 POWERED ASCENT";
    case 32:
      return "P32 CSI";
    case 33:
      return "P33 CDH";
    case 34:
      return "P34 TPI";
    case 35:
      return "P35 TPM (MIDCOURSE)";
    case 41:
      return "P41 RCS THRUSTING";
    case 20:
      return "P20 RENDEZVOUS TRACK";
    default:
      if (activeManeuver === "P12_ASCENT") return "P12 POWERED ASCENT";
      if (activeManeuver === "CSI") return "P32 CSI";
      if (activeManeuver === "CDH") return "P33 CDH";
      if (activeManeuver === "TPI") return "P34 TPI";
      if (activeManeuver === "TPF" || activeManeuver === "DOCKING") return "MANUAL TPF / DOCKING";
      return `P${program} ASCENT / RNDZ`;
  }
}

function formatReentryProgramTitle(program: number): string {
  switch (program) {
    case 40:
      return "P40 TEI";
    case 30:
      return "P30 EXTERNAL ΔV (TEI / MCC)";
    case 61:
      return "P61 ENTRY PREP";
    case 62:
      return "P62 CM/SM SEP";
    case 63:
      return "P63 ENTRY INIT";
    case 64:
      return "P64 ENTRY GUID";
    case 65:
      return "P65 ENTRY UPCTRL";
    case 66:
      return "P66 ENTRY BALLISTIC";
    case 67:
      return "P67 FINAL PHASE";
    case 0:
      return "P00 TRANSEARTH COAST";
    default:
      return `P${program} RETURN / ENTRY`;
  }
}

export function GuidanceInspector({
  dap,
  klumpp,
  vehicle,
  stageId = "POWERED_DESCENT",
  frame,
  launch = null,
  cislunar = null,
  ascent = null,
  reentry = null,
  lvdc = null,
  mission = null,
}: GuidanceInspectorProps) {
  const explain = useExplain();
  const stageMeta = getStageUiMeta(stageId);
  const { capabilities } = stageMeta;
  const effectiveFrame = frame ?? stageMeta.descriptor.frame;
  const isBodyInertial = capabilities.hasCislunar || effectiveFrame.kind === "BODY_INERTIAL";
  if (!dap || !klumpp || !vehicle) {
    return (
      <div className="obs-empty-state">
        <span>
          {capabilities.hasLpd
            ? "AWAITING DAP & KLUMPP GUIDANCE TELEMETRY..."
            : capabilities.hasReentry
              ? "AWAITING P40 / P61–P67 RETURN & ENTRY TELEMETRY..."
              : capabilities.hasAscent
                ? "AWAITING P12 / P32–P35 ASCENT & RENDEZVOUS TELEMETRY..."
                : capabilities.hasCislunar
                  ? "AWAITING P15 / P40 CISLUNAR GUIDANCE TELEMETRY..."
                  : "AWAITING P11 / IGM ASCENT GUIDANCE TELEMETRY..."}
        </span>
      </div>
    );
  }

  const cmdThrottlePct = Math.max(0, Math.min(100, safeFinite(klumpp.commandedThrottle, 0) * 100));
  const actThrottlePct = Math.max(
    0,
    Math.min(100, safeFinite(vehicle.dps.throttleActual, 0) * 100)
  );
  const lpdAngle = Math.max(0, Math.min(45, safeFinite(klumpp.lpdAngleDeg, 0)));
  const lpdPct = (lpdAngle / 45) * 100;

  const { imu, radar } = vehicle;
  const sigPct = Math.max(0, Math.min(100, safeFinite(radar.signalStrength, 0) * 100));
  const attErr = klumpp.attitudeErrorDeg;
  const showLvdcPanel = lvdc !== null && lvdc.authority !== "DETACHED";
  const lvdcIsPrimary = lvdc?.authority === "LVDC_PRIMARY";
  const lvdcDetached = lvdc?.authority === "DETACHED";

  const agcSectionHeading = capabilities.hasLpd
    ? "KLUMPP GUIDANCE"
    : capabilities.hasReentry
      ? "CMC P40 / P61–P67 ENTRY GUIDANCE"
      : capabilities.hasAscent
        ? "LGC P12 / P32–P35 GUIDANCE"
        : capabilities.hasCislunar
          ? showLvdcPanel
            ? "CMC P15 TLI MONITOR (BACKUP)"
            : lvdcDetached
              ? "CMC P20 / P40 PRIMARY GUIDANCE"
              : "P15 / P40 CISLUNAR GUIDANCE"
          : "CMC P11 ASCENT MONITOR (BACKUP)";

  return (
    <div className="obs-inspector-stack" data-testid="guidance-inspector">
      {/* 3-Axis DAP / TVC Phase-Plane Portraits */}
      <section className="obs-subpanel" aria-label="3-Axis Digital Autopilot Phase Planes">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">
            {capabilities.hasAero
              ? "TVC / ATTITUDE PHASE PLANES"
              : capabilities.hasReentry
                ? reentry?.smJettisoned
                  ? "12-JET CM-RCS ENTRY DAP"
                  : "CMC / SM-RCS PHASE PLANES"
                : capabilities.hasCislunar
                  ? "CMC / SM RCS PHASE PLANES"
                  : capabilities.hasAscent
                    ? "LM ASCENT DAP PHASE PLANES"
                    : "DAP PHASE-PLANE PORTRAITS"}
          </span>
          <div className="obs-flag-strip">
            <span
              className={`obs-flag ${dap.wideDeadband ? "is-on obs-flag--amber" : ""}`}
              {...explain("dap-db", () => buildDapFlagPopup("DEADBAND", dap), "left")}
            >
              {dap.wideDeadband ? "WIDE DB" : "TIGHT DB"}
            </span>
            <span
              className={`obs-flag ${dap.minImpulseMode ? "is-on obs-flag--violet" : ""}`}
              {...explain("dap-minimp", () => buildDapFlagPopup("MIN_IMP", dap), "left")}
            >
              MIN IMP
            </span>
          </div>
        </header>

        <div className="obs-pp-grid">
          <PhasePlaneChart plane={dap.pitch} />
          <PhasePlaneChart plane={dap.roll} />
          <PhasePlaneChart plane={dap.yaw} />
        </div>
      </section>

      {/* IBM Saturn V LVDC / ST-124M Primary Flight Computer Block (Launch & S-IVB TLI) */}
      {showLvdcPanel && lvdc && (
        <section
          className="obs-subpanel"
          aria-label="IBM Saturn V LVDC and ST-124M Guidance"
          data-testid="lvdc-guidance-panel"
        >
          <header
            className="obs-subpanel-header"
            {...explain("lvdc-overview", () => buildLvdcPopup("OVERVIEW", lvdc, stageId), "left")}
          >
            <span className="obs-subhead">IBM SATURN V LVDC / ST-124M</span>
            <div className="obs-panel-meta">
              <span
                className={`obs-badge ${lvdcIsPrimary ? "obs-badge--cyan" : "obs-badge--amber"}`}
                data-testid="lvdc-authority-status"
              >
                {lvdcIsPrimary ? "LVDC PRIMARY" : "CMC BACKUP"}
              </span>
            </div>
          </header>

          <div
            className="obs-kv-group"
            {...explain("lvdc-nav", () => buildLvdcPopup("OVERVIEW", lvdc, stageId), "left")}
          >
            <div className="obs-kv">
              <span>MAJOR MODE / CYC</span>
              <span className="obs-val obs-txt-cyan" data-testid="lvdc-major-mode">
                {lvdc.majorModeLabel} ·{" "}
                {Math.trunc(safeFinite(lvdc.cycleCount, 0)).toLocaleString()}
              </span>
            </div>
            <div className="obs-kv">
              <span>ST-124M SPD / ALT</span>
              <span className="obs-val" data-testid="lvdc-st124m-nav">
                {formatSpeed(lvdc.navSpeedMps)} · {formatDistance(lvdc.navAltitudeM)}
              </span>
            </div>
          </div>

          <div
            className="obs-kv-group"
            {...explain("lvdc-steering", () => buildLvdcPopup("STEERING", lvdc, stageId), "left")}
          >
            <div className="obs-kv">
              <span>IGM P / Y / R CMD</span>
              <span className="obs-val obs-txt-violet" data-testid="lvdc-igm-cmd">
                {formatSigned(lvdc.igmPitchCmdDeg, 1)}° / {formatSigned(lvdc.igmYawCmdDeg, 1)}° /{" "}
                {formatSigned(lvdc.igmRollCmdDeg, 1)}°
              </span>
            </div>
            <div className="obs-kv">
              <span>TVC GIMBAL CMD</span>
              <span className="obs-val obs-txt-amber" data-testid="lvdc-tvc-cmd">
                {formatRadAsDeg(lvdc.gimbalPitchCmdRad, 2)} /{" "}
                {formatRadAsDeg(lvdc.gimbalYawCmdRad, 2)}
              </span>
            </div>
            <div className="obs-kv">
              <span>VG / TGO CUTOFF</span>
              <span className="obs-val obs-txt-emerald" data-testid="lvdc-vg-tgo">
                {safeFinite(lvdc.velocityToGoMps, 0).toFixed(1)} m/s ·{" "}
                {safeFinite(lvdc.timeToCutoffSec, 0).toFixed(1)} s
              </span>
            </div>
          </div>

          <div
            className="obs-saturn-discrete-strip"
            aria-label="LVDC IU Discretes"
            data-testid="lvdc-discretes"
            {...explain("lvdc-discretes", () => buildLvdcPopup("DISCRETES", lvdc, stageId), "left")}
          >
            <span
              className={`obs-flag ${lvdc.discreteFlags.holdDownRelease ? "is-on obs-flag--emerald" : ""}`}
            >
              HOLD-DOWN
            </span>
            <span
              className={`obs-flag ${lvdc.discreteFlags.centerEngineCutoff ? "is-on obs-flag--amber" : ""}`}
            >
              IECO/CECO
            </span>
            <span
              className={`obs-flag ${lvdc.discreteFlags.stageSepArm ? "is-on obs-flag--amber" : ""}`}
            >
              STAGE SEP
            </span>
            <span
              className={`obs-flag ${lvdc.discreteFlags.interstageJettison ? "is-on obs-flag--cyan" : ""}`}
            >
              INTERSTAGE
            </span>
            <span
              className={`obs-flag ${lvdc.discreteFlags.lesJettison ? "is-on obs-flag--cyan" : ""}`}
            >
              LES
            </span>
            <span
              className={`obs-flag ${lvdc.discreteFlags.engineCutoff ? "is-on obs-flag--emerald" : ""}`}
            >
              SECO
            </span>
          </div>
        </section>
      )}

      {/* Guidance Section: Klumpp Powered Descent, LGC Ascent/Rendezvous, CMC Return/Entry, CMC Cislunar, or CMC P11 Ascent Monitor */}
      <section
        className="obs-subpanel"
        aria-label={
          capabilities.hasLpd
            ? "Klumpp Powered Descent Guidance"
            : capabilities.hasReentry
              ? "CMC Return and Atmospheric Entry Guidance"
              : capabilities.hasAscent
                ? "LGC Lunar Ascent and Rendezvous Guidance"
                : capabilities.hasCislunar
                  ? "CMC Cislunar Guidance"
                  : "CMC P11 Ascent Monitor"
        }
        data-testid={
          capabilities.hasLpd
            ? "klumpp-guidance-panel"
            : capabilities.hasReentry
              ? "reentry-guidance-panel"
              : capabilities.hasAscent
                ? "ascent-guidance-panel"
                : capabilities.hasCislunar
                  ? "cislunar-guidance-panel"
                  : "launch-igm-guidance"
        }
      >
        <header
          className="obs-subpanel-header"
          data-testid="guidance-program-header"
          {...explain(
            "klumpp-prog",
            () => buildKlumppPopup("PROGRAM", klumpp, vehicle, stageId, lvdc),
            "left"
          )}
        >
          <span className="obs-subhead">{agcSectionHeading}</span>
          <div className="obs-panel-meta">
            {lvdcDetached && (
              <span
                className="obs-micro-tag obs-micro-tag--emerald"
                data-testid="lvdc-detached-note"
              >
                LVDC DETACHED
              </span>
            )}
            <span className="obs-badge obs-badge--cyan">P{klumpp.program}</span>
            <span className="obs-micro-tag">TGO {safeFinite(klumpp.tgoSec, 0).toFixed(1)}s</span>
          </div>
        </header>

        {/* Throttle Cmd vs Actual (LM DPS only) */}
        {capabilities.hasDpsThrottle && (
          <div
            className="obs-dual-bar-block"
            data-testid="guidance-dps-throttle"
            {...explain(
              "klumpp-throttle",
              () => buildKlumppPopup("THROTTLE", klumpp, vehicle),
              "left"
            )}
          >
            <div className="obs-kv-inline">
              <span className="obs-micro-label">DPS THROTTLE CMD / ACT</span>
              <span className="obs-mono-val">
                <span className="obs-txt-cyan">{cmdThrottlePct.toFixed(1)}%</span>
                {" / "}
                <span className="obs-txt-amber">{actThrottlePct.toFixed(1)}%</span>
              </span>
            </div>
            <div className="obs-dual-meter">
              <div className="obs-meter obs-meter--thin">
                <div
                  className="obs-meter-fill obs-meter-fill--cyan"
                  style={{ width: `${cmdThrottlePct.toFixed(1)}%` }}
                />
              </div>
              <div className="obs-meter obs-meter--thin">
                <div
                  className="obs-meter-fill obs-meter-fill--amber"
                  style={{ width: `${actThrottlePct.toFixed(1)}%` }}
                />
              </div>
            </div>
          </div>
        )}

        {/* Cislunar P15 / P40 Guidance Summary */}
        {capabilities.hasCislunar && (
          <div className="obs-kv-group" data-testid="cislunar-guidance-summary">
            <div className="obs-kv">
              <span>ACTIVE PROGRAM</span>
              <span className="obs-val obs-txt-cyan">
                {klumpp.program === 15
                  ? "P15 S-IVB TLI"
                  : klumpp.program === 30
                    ? "P30 EXTERNAL ΔV"
                    : klumpp.program === 40
                      ? mission?.propellants.lmUndocked
                        ? "P40 DPS BURN (DOI)"
                        : "P40 SPS BURN"
                      : klumpp.program === 20
                        ? cislunar?.stackConfig === "CSM_FREE_TDE"
                          ? "P20 TD&E DOCKING"
                          : "P20 LUNAR ORBIT"
                        : `P${klumpp.program} CISLUNAR NAV`}
              </span>
            </div>
            {cislunar && (
              <>
                <div className="obs-kv">
                  <span>VGO / BURN TIME</span>
                  <span className="obs-val obs-txt-amber">
                    {safeFinite(cislunar.vgoMps, 0).toFixed(1)} m/s ·{" "}
                    {safeFinite(cislunar.burnDurationSec, 0).toFixed(1)} s
                  </span>
                </div>
                <div className="obs-kv">
                  <span>ACTIVE SOI</span>
                  <span
                    className={`obs-val ${cislunar.dominantBody === "MOON" ? "obs-txt-emerald" : "obs-txt-cyan"}`}
                  >
                    {cislunar.dominantBody === "MOON" ? "LUNAR SOI" : "EARTH SOI"}
                    {cislunar.losBehindMoon ? " · FAR-SIDE LOS" : ""}
                  </span>
                </div>
                <div className="obs-kv">
                  <span>PERILUNE / ETA</span>
                  <span className="obs-val obs-txt-emerald">
                    {cislunar.lunarPeriluneAltM !== null
                      ? `${formatDistance(cislunar.lunarPeriluneAltM)} · ${formatPeriluneEta(cislunar.timeToPeriluneSec)}`
                      : "—"}
                  </span>
                </div>
              </>
            )}
            <div className="obs-kv">
              <span>ATT ERR (R/P/Y)</span>
              <span className="obs-val obs-txt-violet">
                {formatSigned(attErr[0], 2)}° / {formatSigned(attErr[1], 2)}° /{" "}
                {formatSigned(attErr[2], 2)}°
              </span>
            </div>
          </div>
        )}

        {/* Stage 4: LGC P12 Powered Ascent & P32-P35 Coelliptic Rendezvous Summary */}
        {capabilities.hasAscent && (
          <div className="obs-kv-group" data-testid="ascent-guidance-summary">
            <div className="obs-kv">
              <span>ACTIVE PROGRAM</span>
              <span className="obs-val obs-txt-emerald" data-testid="ascent-program-title">
                {formatAscentProgramTitle(klumpp.program, ascent?.activeManeuver)}
              </span>
            </div>
            {ascent && (
              <>
                <div className="obs-kv">
                  <span>ACTIVE MANEUVER</span>
                  <span className="obs-val obs-txt-cyan" data-testid="ascent-active-maneuver">
                    {ascent.activeManeuver}
                    {ascent.apsIgnited ? " · RS-18 APS" : ascent.docked ? " · HARD DOCK" : ""}
                  </span>
                </div>
                <div className="obs-kv">
                  <span>VGO / BURN TGO</span>
                  <span className="obs-val obs-txt-amber">
                    {safeFinite(ascent.velocityToGoMps, 0).toFixed(1)} m/s ·{" "}
                    {safeFinite(ascent.timeToCutoffSec, 0).toFixed(1)} s
                  </span>
                </div>
                <div className="obs-kv" data-testid="ascent-guidance-next-maneuver">
                  <span>NEXT MANEUVER</span>
                  <span className="obs-val obs-txt-emerald">
                    {ascent.nextManeuverEtaSec !== null || ascent.nextManeuverDvMps !== null
                      ? `ETA ${formatPeriluneEta(ascent.nextManeuverEtaSec)}${
                          ascent.nextManeuverDvMps !== null
                            ? ` · ΔV ${safeFinite(ascent.nextManeuverDvMps, 0).toFixed(1)} m/s`
                            : ""
                        }`
                      : "—"}
                  </span>
                </div>
              </>
            )}
            <div className="obs-kv">
              <span>ATT ERR (R/P/Y)</span>
              <span className="obs-val obs-txt-violet">
                {formatSigned(attErr[0], 2)}° / {formatSigned(attErr[1], 2)}° /{" "}
                {formatSigned(attErr[2], 2)}°
              </span>
            </div>
          </div>
        )}

        {/* Stage 5: CMC P40 TEI & P61-P67 Atmospheric Entry Guidance Summary */}
        {capabilities.hasReentry && (
          <div className="obs-kv-group" data-testid="reentry-guidance-summary">
            <div
              className="obs-kv"
              {...explain(
                "reentry-guidance-prog",
                () => buildKlumppPopup("PROGRAM", klumpp, vehicle, stageId, lvdc, effectiveFrame),
                "left"
              )}
            >
              <span>ACTIVE PROGRAM</span>
              <span className="obs-val obs-txt-violet" data-testid="reentry-program-title">
                {formatReentryProgramTitle(klumpp.program)}
              </span>
            </div>
            {reentry && (
              <>
                <div
                  className="obs-kv"
                  data-testid="reentry-guidance-bank"
                  {...explain(
                    "reentry-guidance-bank",
                    () => buildReentryThermalPopup(reentry),
                    "left"
                  )}
                >
                  <span>BANK CMD / ACT</span>
                  <span className="obs-val obs-txt-cyan">
                    {formatSigned(reentry.commandedBankAngleDeg, 1)}° /{" "}
                    {formatSigned(reentry.bankAngleDeg, 1)}° · L/D{" "}
                    {safeFinite(reentry.liftToDrag, 0).toFixed(2)}
                  </span>
                </div>
                <div
                  className="obs-kv"
                  data-testid="reentry-guidance-corridor"
                  {...explain(
                    "reentry-guidance-corridor",
                    () => buildReentryThermalPopup(reentry),
                    "left"
                  )}
                >
                  <span>PRED EI CORRIDOR</span>
                  <span className="obs-val obs-txt-emerald">
                    {reentry.predictedEntryPerigeeAltM !== null ||
                    reentry.predictedEntryGammaDeg !== null
                      ? `${
                          reentry.predictedEntryPerigeeAltM !== null
                            ? `Pe ${formatDistance(reentry.predictedEntryPerigeeAltM)}`
                            : "Pe —"
                        } · ${
                          reentry.predictedEntryGammaDeg !== null
                            ? `γ ${formatSigned(reentry.predictedEntryGammaDeg, 2)}°`
                            : "γ —"
                        }`
                      : `LIVE γ ${formatSigned(reentry.flightPathAngleDeg, 2)}°`}
                  </span>
                </div>
                <div
                  className="obs-kv"
                  data-testid="reentry-guidance-hornet"
                  {...explain(
                    "reentry-guidance-hornet",
                    () => buildReentryElsPopup(reentry),
                    "left"
                  )}
                >
                  <span>RANGE TO HORNET</span>
                  <span className="obs-val obs-txt-amber">
                    {formatDistance(reentry.rangeToHornetM)}
                    {reentry.commBlackout ? " · BLACKOUT" : ""}
                  </span>
                </div>
              </>
            )}
            <div className="obs-kv">
              <span>ATT ERR (R/P/Y)</span>
              <span className="obs-val obs-txt-violet">
                {formatSigned(attErr[0], 2)}° / {formatSigned(attErr[1], 2)}° /{" "}
                {formatSigned(attErr[2], 2)}°
              </span>
            </div>
          </div>
        )}

        {/* Saturn V P11 / IGM Ascent Guidance Summary */}
        {capabilities.hasLaunchStaging && (
          <div className="obs-kv-group" data-testid="launch-igm-summary">
            <div className="obs-kv">
              <span>GUIDANCE MODE</span>
              <span className="obs-val obs-txt-cyan">
                {launch
                  ? launch.activeStage === 1
                    ? "S-IC PITCH PROGRAM"
                    : launch.activeStage === 4
                      ? "SECO-1 ORBIT MONITOR"
                      : `IGM CLOSED-LOOP (${launch.stageName})`
                  : "P11 EOI MONITOR"}
              </span>
            </div>
            <div className="obs-kv">
              <span>ATT ERR (R/P/Y)</span>
              <span className="obs-val obs-txt-violet">
                {formatSigned(attErr[0], 2)}° / {formatSigned(attErr[1], 2)}° /{" "}
                {formatSigned(attErr[2], 2)}°
              </span>
            </div>
            {launch && (
              <div className="obs-kv">
                <span>AZIMUTH / DOWNRANGE</span>
                <span className="obs-val obs-txt-amber">
                  {Math.round(launch.launchAzimuthDeg).toString().padStart(3, "0")}° ·{" "}
                  {formatDistance(launch.downrangeM)}
                </span>
              </div>
            )}
          </div>
        )}

        {/* Dynamically Solved Continuous Mission Maneuver Windows & Frame Handoffs */}
        {mission &&
          (mission.tliWindowSec !== null ||
            mission.mcc2DeltaVMps !== null ||
            mission.doiWindowSec !== null ||
            (mission.ascentWindowSec !== null && mission.ascentWindowSec !== undefined) ||
            (mission.teiWindowSec !== null && mission.teiWindowSec !== undefined) ||
            (mission.mccReturnDeltaVMps !== null && mission.mccReturnDeltaVMps !== undefined) ||
            mission.handoffCount > 0) && (
            <div className="obs-kv-group" data-testid="guidance-mission-windows">
              {mission.tliWindowSec !== null && (
                <div
                  className="obs-kv"
                  {...explain(
                    "guidance-mission-tli",
                    () => buildMissionManeuverWindowsPopup(mission),
                    "left"
                  )}
                >
                  <span>TLI WINDOW</span>
                  <span className="obs-val obs-txt-cyan">
                    GET {formatGet(mission.tliWindowSec)}
                  </span>
                </div>
              )}
              {mission.mcc2DeltaVMps !== null && (
                <div
                  className="obs-kv"
                  {...explain(
                    "guidance-mission-mcc2",
                    () => buildMissionManeuverWindowsPopup(mission),
                    "left"
                  )}
                >
                  <span>MCC-2 ΔV</span>
                  <span className="obs-val obs-txt-amber">
                    {safeFinite(mission.mcc2DeltaVMps, 0).toFixed(2)} m/s
                  </span>
                </div>
              )}
              {mission.doiWindowSec !== null && (
                <div
                  className="obs-kv"
                  {...explain(
                    "guidance-mission-doi",
                    () => buildMissionManeuverWindowsPopup(mission),
                    "left"
                  )}
                >
                  <span>DOI WINDOW</span>
                  <span className="obs-val obs-txt-emerald">
                    GET {formatGet(mission.doiWindowSec)}
                  </span>
                </div>
              )}
              {mission.ascentWindowSec !== null && mission.ascentWindowSec !== undefined && (
                <div
                  className="obs-kv"
                  data-testid="guidance-ascent-window"
                  {...explain(
                    "guidance-mission-ascent",
                    () => buildMissionManeuverWindowsPopup(mission),
                    "left"
                  )}
                >
                  <span>ASCENT WINDOW</span>
                  <span className="obs-val obs-txt-emerald">
                    GET {formatGet(mission.ascentWindowSec)}
                  </span>
                </div>
              )}
              {mission.teiWindowSec !== null && mission.teiWindowSec !== undefined && (
                <div
                  className="obs-kv"
                  data-testid="guidance-tei-window"
                  {...explain(
                    "guidance-mission-tei",
                    () => buildMissionManeuverWindowsPopup(mission),
                    "left"
                  )}
                >
                  <span>TEI WINDOW</span>
                  <span className="obs-val obs-txt-cyan">
                    GET {formatGet(mission.teiWindowSec)}
                  </span>
                </div>
              )}
              {mission.mccReturnDeltaVMps !== null && mission.mccReturnDeltaVMps !== undefined && (
                <div
                  className="obs-kv"
                  data-testid="guidance-mcc5-dv"
                  {...explain(
                    "guidance-mission-mcc5",
                    () => buildMissionManeuverWindowsPopup(mission),
                    "left"
                  )}
                >
                  <span>MCC-5 ΔV</span>
                  <span className="obs-val obs-txt-amber">
                    {safeFinite(mission.mccReturnDeltaVMps, 0).toFixed(2)} m/s
                  </span>
                </div>
              )}
              <div
                className="obs-kv"
                {...explain(
                  "guidance-mission-handoffs",
                  () => buildMissionHandoffPopup(mission),
                  "left"
                )}
              >
                <span>FRAME HANDOFFS</span>
                <span className="obs-val obs-txt-cyan">
                  {mission.handoffCount} EXACT · {mission.activeLeg}
                </span>
              </div>
            </div>
          )}

        {/* Target vs Actual State Vector Table */}
        <table
          className="obs-table obs-table--compact obs-table--klumpp"
          aria-label="Guidance Target vs Actual"
          data-testid="guidance-state-table"
          {...explain(
            "klumpp-state",
            () => buildKlumppPopup("STATE", klumpp, vehicle, stageId, lvdc, effectiveFrame),
            "left"
          )}
        >
          <colgroup>
            <col style={{ width: "18%" }} />
            <col style={{ width: "27%" }} />
            <col style={{ width: "26%" }} />
            <col style={{ width: "29%" }} />
          </colgroup>
          <thead>
            <tr>
              <th>AXIS</th>
              <th>ACTUAL</th>
              <th>TARGET</th>
              <th>CMD ACC</th>
            </tr>
          </thead>
          <tbody>
            {(isBodyInertial ? (["X", "Y", "Z"] as const) : (["E", "N", "U"] as const)).map(
              (axis, i) => (
                <tr key={axis}>
                  <td className="obs-txt-cyan">{axis} POS</td>
                  <td>
                    {isBodyInertial
                      ? formatHudDistance(vehicle.positionEnuM[i])
                      : formatDistance(vehicle.positionEnuM[i])}
                  </td>
                  <td className="obs-txt-dim">
                    {isBodyInertial
                      ? formatHudDistance(klumpp.targetPosEnuM[i])
                      : formatDistance(klumpp.targetPosEnuM[i])}
                  </td>
                  <td className="obs-txt-violet">
                    {formatSigned(klumpp.commandedAccelEnuMps2[i], 2)} m/s²
                  </td>
                </tr>
              )
            )}
            {(["Vx", "Vy", "Vz"] as const).map((axis, i) => (
              <tr key={axis}>
                <td className="obs-txt-amber">{axis}</td>
                <td>{formatSigned(vehicle.velocityEnuMps[i], 2)}</td>
                <td className="obs-txt-dim">{formatSigned(klumpp.targetVelEnuMps[i], 2)}</td>
                <td className="obs-txt-muted">
                  Δ {formatSigned(vehicle.velocityEnuMps[i] - klumpp.targetVelEnuMps[i], 2)}
                </td>
              </tr>
            ))}
          </tbody>
        </table>

        {/* LPD Angle Gauge & Redesignation (LM P64/P66 only) */}
        {capabilities.hasLpd && (
          <div
            className="obs-lpd-gauge"
            data-testid="guidance-lpd-gauge"
            {...explain("klumpp-lpd", () => buildKlumppPopup("LPD", klumpp, vehicle), "left")}
          >
            <div className="obs-kv-inline">
              <span className="obs-micro-label">LPD LOOK ANGLE (0°–45°)</span>
              <span className="obs-mono-val obs-txt-cyan">{lpdAngle.toFixed(1)}°</span>
            </div>
            <div className="obs-gauge-track">
              <div className="obs-gauge-fill" style={{ width: `${lpdPct.toFixed(1)}%` }} />
              <div className="obs-gauge-tick" style={{ left: "33.3%" }} />
              <div className="obs-gauge-tick" style={{ left: "66.6%" }} />
            </div>
            <div className="obs-kv-inline obs-kv-inline--dim">
              <span>REDESIGNATION OFFSET</span>
              <span>
                E {formatSigned(klumpp.redesignationOffsetEnuM[0], 1)}m · N{" "}
                {formatSigned(klumpp.redesignationOffsetEnuM[1], 1)}m
              </span>
            </div>
          </div>
        )}
      </section>

      {/* Sensor Signal Monitor: IMU (+ 4-Beam Landing Radar or Rendezvous Radar when stage supports it) */}
      <section
        className="obs-subpanel"
        aria-label={
          capabilities.hasLandingRadar
            ? "IMU and Landing Radar Sensors"
            : capabilities.hasAscent
              ? "LGC IMU and Rendezvous Radar Sensors"
              : "CMC Inertial Platform Sensors"
        }
      >
        <header className="obs-subpanel-header">
          <span className="obs-subhead">
            {capabilities.hasLandingRadar
              ? "IMU & LANDING RADAR"
              : capabilities.hasAscent
                ? "LGC IMU & RENDEZVOUS RADAR"
                : "CMC INERTIAL PLATFORM (IMU)"}
          </span>
          <div className="obs-flag-strip">
            <span className={`obs-flag ${imu.gimbalLockWarning ? "is-on obs-flag--crimson" : ""}`}>
              GIMBAL LOCK
            </span>
            {capabilities.hasLandingRadar && (
              <span className={`obs-flag ${radar.dataGood ? "is-on obs-flag--emerald" : ""}`}>
                LR DATA GOOD
              </span>
            )}
            {capabilities.hasAscent && ascent && (
              <span
                className={`obs-flag ${ascent.radarLocked ? "is-on obs-flag--emerald" : ""}`}
                data-testid="guidance-rr-lock-flag"
              >
                {ascent.radarLocked ? "RR LOCK" : "RR SEARCH"}
              </span>
            )}
          </div>
        </header>

        <div className="obs-sensor-split">
          <div
            className="obs-kv-group"
            {...explain("sensor-gimbals", () => buildSensorPopup("IMU_GIMBALS", vehicle), "left")}
          >
            <span className="obs-micro-label">IMU CDU GIMBALS</span>
            <div className="obs-kv">
              <span>OUTER X</span>
              <span className="obs-val">{formatRadAsDeg(imu.gimbalAnglesRad[0])}</span>
            </div>
            <div className="obs-kv">
              <span>INNER Y</span>
              <span className="obs-val">{formatRadAsDeg(imu.gimbalAnglesRad[1])}</span>
            </div>
            <div className="obs-kv">
              <span>MID Z</span>
              <span
                className={`obs-val ${
                  Math.abs(safeFinite(imu.gimbalAnglesRad[2], 0) * RAD_TO_DEG) >= 70
                    ? "obs-txt-crimson"
                    : ""
                }`}
              >
                {formatRadAsDeg(imu.gimbalAnglesRad[2])}
              </span>
            </div>
          </div>

          <div
            className="obs-kv-group"
            {...explain("sensor-pipa", () => buildSensorPopup("PIPA", vehicle), "left")}
          >
            <span className="obs-micro-label">PIPA PULSES (CUM)</span>
            <div className="obs-kv">
              <span>PIPA X</span>
              <span className="obs-val">{Math.trunc(safeFinite(imu.pipaPulsesTotal[0], 0))}</span>
            </div>
            <div className="obs-kv">
              <span>PIPA Y</span>
              <span className="obs-val">{Math.trunc(safeFinite(imu.pipaPulsesTotal[1], 0))}</span>
            </div>
            <div className="obs-kv">
              <span>PIPA Z</span>
              <span className="obs-val">{Math.trunc(safeFinite(imu.pipaPulsesTotal[2], 0))}</span>
            </div>
          </div>
        </div>

        {/* Rendezvous Radar Telemetry Strip (LM Lunar Ascent & Rendezvous only) */}
        {capabilities.hasAscent && ascent && (
          <div
            className="obs-radar-block"
            data-testid="rendezvous-radar-block"
            {...explain(
              "guidance-rr-track",
              () => buildAscentRadarTrackPopup("RADAR_TRACK", ascent),
              "left"
            )}
          >
            <div className="obs-radar-metrics">
              <div className="obs-kv">
                <span>CSM RANGE</span>
                <span className="obs-val obs-txt-cyan">{formatDistance(ascent.csmRangeM)}</span>
              </div>
              <div className="obs-kv">
                <span>RANGE RATE</span>
                <span className="obs-val">{formatSpeed(ascent.csmRangeRateMps, true)}</span>
              </div>
              <div className="obs-kv">
                <span>ELEV / Δh</span>
                <span className="obs-val obs-txt-emerald">
                  {safeFinite(ascent.csmElevationDeg, 0).toFixed(1)}° ·{" "}
                  {formatDistance(ascent.deltaAltitudeM)}
                </span>
              </div>
            </div>
          </div>
        )}

        {/* Landing Radar Telemetry & 4 Beams (LM Powered Descent only) */}
        {capabilities.hasLandingRadar && (
          <div className="obs-radar-block" data-testid="landing-radar-block">
            <div
              className="obs-radar-flags"
              {...explain("sensor-radar", () => buildSensorPopup("RADAR_STATUS", vehicle), "left")}
            >
              <span className={`obs-flag ${radar.powered ? "is-on obs-flag--cyan" : ""}`}>
                PWR {radar.powered ? "ON" : "OFF"}
              </span>
              <span className="obs-flag is-on">ANT POS {radar.antennaPosition}</span>
              <span className={`obs-flag ${radar.rangeLock ? "is-on obs-flag--emerald" : ""}`}>
                RNG LOCK
              </span>
              <span className={`obs-flag ${radar.velocityLock ? "is-on obs-flag--emerald" : ""}`}>
                VEL LOCK
              </span>
            </div>

            <div
              className="obs-radar-metrics"
              {...explain(
                "sensor-radar-metrics",
                () => buildSensorPopup("RADAR_STATUS", vehicle),
                "left"
              )}
            >
              <div className="obs-kv">
                <span>LR ALT</span>
                <span className="obs-val obs-txt-emerald">
                  {radar.altitudeM !== null ? formatDistance(radar.altitudeM) : "UNLOCKED"}
                </span>
              </div>
              <div className="obs-kv">
                <span>SLANT RNG</span>
                <span className="obs-val">
                  {radar.slantRangeM !== null ? formatDistance(radar.slantRangeM) : "—"}
                </span>
              </div>
              <div className="obs-kv">
                <span>LR VEL (B)</span>
                <span className="obs-val">
                  {radar.velocityBodyMps
                    ? `${formatSigned(radar.velocityBodyMps[0], 1)}, ${formatSigned(radar.velocityBodyMps[1], 1)}, ${formatSigned(radar.velocityBodyMps[2], 1)}`
                    : "—"}
                </span>
              </div>
            </div>

            <div
              className="obs-exec-bar-row"
              {...explain(
                "sensor-radar-sig",
                () => buildSensorPopup("RADAR_SIGNAL", vehicle),
                "left"
              )}
            >
              <span className="obs-micro-label">LR SIG</span>
              <div className="obs-meter">
                <div
                  className={`obs-meter-fill ${sigPct > 40 ? "obs-meter-fill--emerald" : "obs-meter-fill--amber"}`}
                  style={{ width: `${sigPct.toFixed(0)}%` }}
                />
              </div>
              <span className="obs-mono-val">{sigPct.toFixed(0)}%</span>
            </div>

            <div className="obs-beam-grid">
              {radar.beams.map((beam) => (
                <div
                  key={beam.id}
                  className={`obs-beam-chip ${beam.locked ? "is-locked" : ""}`}
                  {...explain(`beam-${beam.id}`, () => buildRadarBeamPopup(beam), "left")}
                >
                  <span className="obs-beam-name">
                    B{beam.id} {beam.kind === "range" ? "RNG" : "VEL"}
                  </span>
                  <span className="obs-beam-val">
                    {beam.locked
                      ? beam.kind === "range" && beam.slantRangeM !== null
                        ? formatDistance(beam.slantRangeM)
                        : beam.dopplerVelMps !== null
                          ? `${formatSigned(beam.dopplerVelMps, 1)} m/s`
                          : "LOCK"
                      : "NO LOCK"}
                  </span>
                </div>
              ))}
            </div>
          </div>
        )}
      </section>
    </div>
  );
}
