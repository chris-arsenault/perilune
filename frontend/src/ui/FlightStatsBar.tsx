import { useMemo } from "react";
import {
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  ZERO_VEC3,
  type ReferenceFrameDescriptor,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { useExplain } from "./observatoryPopupContext";
import {
  computeOrbitalFlightStats,
  formatApsisLabel,
  formatHudDistance,
  formatHudSpeed,
} from "./orbitalStats";
import { buildFlightStatPopup } from "./popupContentTopBar";

export interface FlightStatsBarProps {
  vehicle: VehicleState6Dof | null;
  targetSiteEnuM?: Vec3;
  frame?: ReferenceFrameDescriptor;
}

export function FlightStatsBar({
  vehicle,
  targetSiteEnuM = ZERO_VEC3,
  frame = MOON_TRANQUILITY_FRAME_DESCRIPTOR,
}: FlightStatsBarProps) {
  const explain = useExplain();
  const stats = useMemo(
    () => (vehicle ? computeOrbitalFlightStats(vehicle, targetSiteEnuM, frame) : null),
    [vehicle, targetSiteEnuM, frame]
  );

  if (!stats) {
    return (
      <section
        className="obs-flight-stats obs-flight-stats--standby"
        aria-label="Flight Telemetry Readout"
        data-testid="flight-stats-bar"
      >
        <div className="obs-fs-cell obs-fs-cell--vel">
          <div className="obs-fs-row">
            <span className="obs-fs-label">VEL</span>
            <span className="obs-fs-val obs-fs-val--cyan">---.- m/s</span>
          </div>
          <div className="obs-fs-sub">
            <span>V↓ --.-</span>
            <span>V→ --.-</span>
          </div>
        </div>
        <div className="obs-fs-cell obs-fs-cell--alt">
          <div className="obs-fs-row">
            <span className="obs-fs-label">ALT</span>
            <span className="obs-fs-val">--- m</span>
          </div>
          <div className="obs-fs-sub">
            <span>TERRAIN AGL</span>
          </div>
        </div>
        <div className="obs-fs-cell obs-fs-cell--tgt">
          <div className="obs-fs-row">
            <span className="obs-fs-label">TGT</span>
            <span className="obs-fs-val obs-fs-val--cyan">--- m</span>
          </div>
          <div className="obs-fs-sub">
            <span>TRANQUILITY</span>
          </div>
        </div>
      </section>
    );
  }

  const lowFuel = vehicle?.propellant.lowLevelLight || stats.dpsPropellantPct < 10;
  const criticalFuel = stats.dpsPropellantPct < 3;
  const fuelColorClass = criticalFuel
    ? "obs-fs-val--crimson"
    : lowFuel
      ? "obs-fs-val--amber"
      : "obs-fs-val--emerald";

  const apText = formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime);
  const peText = formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime);

  const incText =
    stats.inclinationDeg !== null
      ? `${stats.inclinationDeg.toFixed(1)}° ${stats.isRetrograde ? "RET" : "PRO"}`
      : "---";

  const targetCue =
    stats.targetDistanceM < 1.0
      ? "ON SITE"
      : `${Math.round(stats.targetBearingDeg).toString().padStart(3, "0")}° ${stats.targetCardinal}`;

  const deltaVText = `${Math.round(stats.remainingDeltaVMps)} m/s`;
  const thrustActive = stats.thrustKn > 0.05;

  return (
    <section
      className="obs-flight-stats"
      aria-label="Flight Telemetry Readout"
      data-testid="flight-stats-bar"
    >
      {/* VELOCITY */}
      <div
        className="obs-fs-cell obs-fs-cell--vel"
        data-testid="fs-velocity"
        {...explain("fs-vel", () => buildFlightStatPopup("VEL", stats, vehicle), "bottom")}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">VEL</span>
          <span className="obs-fs-val obs-fs-val--cyan">
            {formatHudSpeed(stats.surfaceSpeedMps)} <span className="obs-fs-unit">m/s</span>
          </span>
        </div>
        <div className="obs-fs-sub">
          <span className="obs-fs-sub-item">
            <span className="obs-fs-sub-key">V↓</span>{" "}
            {formatHudSpeed(stats.verticalSpeedMps, true)}
          </span>
          <span className="obs-fs-sub-item">
            <span className="obs-fs-sub-key">V→</span> {formatHudSpeed(stats.horizontalSpeedMps)}
          </span>
        </div>
      </div>

      {/* ALTITUDE */}
      <div
        className="obs-fs-cell obs-fs-cell--alt"
        data-testid="fs-altitude"
        {...explain("fs-alt", () => buildFlightStatPopup("ALT", stats, vehicle), "bottom")}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">ALT</span>
          <span className="obs-fs-val">{formatHudDistance(stats.altitudeM)}</span>
        </div>
        <div className="obs-fs-sub">
          <span className="obs-fs-sub-item">
            <span className="obs-fs-sub-key">AGL</span>{" "}
            {stats.isSurface ? "CONTACT" : vehicle?.radar.rangeLock ? "LR LOCK" : "INERTIAL"}
          </span>
        </div>
      </div>

      {/* TARGET */}
      <div
        className="obs-fs-cell obs-fs-cell--tgt"
        data-testid="fs-target"
        {...explain("fs-tgt", () => buildFlightStatPopup("TGT", stats, vehicle), "bottom")}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">TGT</span>
          <span className="obs-fs-val obs-fs-val--cyan">
            {formatHudDistance(stats.targetDistanceM)}
          </span>
        </div>
        <div className="obs-fs-sub">
          <span className="obs-fs-sub-item">
            <span className="obs-fs-sub-key">BRG</span> {targetCue}
          </span>
        </div>
      </div>

      {/* THRUST / TWR */}
      <div
        className="obs-fs-cell obs-fs-cell--thrust"
        data-testid="fs-thrust"
        {...explain("fs-thr", () => buildFlightStatPopup("THR", stats, vehicle), "bottom")}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">THR</span>
          <span
            className={`obs-fs-val ${thrustActive ? "obs-fs-val--amber" : "obs-fs-val--muted"}`}
          >
            {stats.thrustKn.toFixed(1)} <span className="obs-fs-unit">kN</span>
          </span>
        </div>
        <div className="obs-fs-sub">
          <span className="obs-fs-sub-item">
            <span className="obs-fs-sub-key">TWR</span>{" "}
            <span className={thrustActive ? "obs-fs-accent--amber" : ""}>
              {stats.lunarTwr.toFixed(2)}
            </span>
          </span>
        </div>
      </div>

      {/* FUEL / DELTA-V */}
      <div
        className="obs-fs-cell obs-fs-cell--fuel"
        data-testid="fs-fuel"
        {...explain("fs-fuel", () => buildFlightStatPopup("FUEL", stats, vehicle), "bottom")}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">FUEL</span>
          <span className={`obs-fs-val ${fuelColorClass}`}>
            {stats.dpsPropellantPct.toFixed(1)}
            <span className="obs-fs-unit">%</span>
          </span>
        </div>
        <div className="obs-fs-sub">
          <span className="obs-fs-sub-item">
            <span className="obs-fs-sub-key">ΔV</span>{" "}
            <span className={fuelColorClass}>{deltaVText}</span>
          </span>
        </div>
      </div>

      {/* ORBIT (Ap / Pe / INC) */}
      <div
        className="obs-fs-cell obs-fs-cell--orbit"
        data-testid="fs-orbit"
        {...explain("fs-orb", () => buildFlightStatPopup("ORB", stats, vehicle), "bottom")}
      >
        {stats.isSurface ? (
          <>
            <div className="obs-fs-row">
              <span className="obs-fs-label">ORB</span>
              <span className="obs-fs-val obs-fs-val--emerald" data-testid="fs-orbit-regime">
                SURFACE
              </span>
            </div>
            <div className="obs-fs-sub">
              <span className="obs-fs-sub-item">TRANQUILITY BASE</span>
            </div>
          </>
        ) : (
          <>
            <div className="obs-fs-row obs-fs-row--orbit">
              <span className="obs-fs-pair">
                <span className="obs-fs-label">Ap</span>
                <span className="obs-fs-val" data-testid="fs-ap">
                  {apText}
                </span>
              </span>
              <span className="obs-fs-pair">
                <span className="obs-fs-label">Pe</span>
                <span
                  className={`obs-fs-val ${stats.isSuborbital ? "obs-fs-val--amber" : ""}`}
                  data-testid="fs-pe"
                >
                  {peText}
                </span>
              </span>
            </div>
            <div className="obs-fs-sub">
              <span className="obs-fs-sub-item" data-testid="fs-inc">
                <span className="obs-fs-sub-key">INC</span> {incText}
              </span>
            </div>
          </>
        )}
      </div>
    </section>
  );
}
