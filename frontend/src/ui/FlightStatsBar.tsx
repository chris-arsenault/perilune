import { useMemo } from "react";
import {
  EARTH_KSC_FRAME_DESCRIPTOR,
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  STANDARD_G0,
  ZERO_VEC3,
  type LaunchVehicleTelemetry,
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
  launch?: LaunchVehicleTelemetry | null;
}

export function FlightStatsBar({
  vehicle,
  targetSiteEnuM = ZERO_VEC3,
  frame,
  launch = null,
}: FlightStatsBarProps) {
  const explain = useExplain();
  const effectiveFrame =
    frame ?? (launch ? EARTH_KSC_FRAME_DESCRIPTOR : MOON_TRANQUILITY_FRAME_DESCRIPTOR);
  const stats = useMemo(
    () => (vehicle ? computeOrbitalFlightStats(vehicle, targetSiteEnuM, effectiveFrame) : null),
    [vehicle, targetSiteEnuM, effectiveFrame]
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

  const effectiveThrustKn = launch ? launch.engineThrustN / 1000 : stats.thrustKn;
  const thrustActive = effectiveThrustKn > 0.05;
  const useMegaNewtons = effectiveThrustKn >= 1_000;
  const thrustMn = effectiveThrustKn / 1_000;
  const thrustDisplayVal = useMegaNewtons
    ? thrustMn.toFixed(thrustMn >= 10 ? 1 : 2)
    : effectiveThrustKn.toFixed(1);
  const thrustDisplayUnit = useMegaNewtons ? "MN" : "kN";

  const effectiveTwr =
    launch && vehicle && vehicle.mass.totalMassKg > 0 && stats.localGravityMps2 > 0
      ? launch.engineThrustN / (vehicle.mass.totalMassKg * stats.localGravityMps2)
      : stats.lunarTwr;

  const propPct = launch ? launch.stagePropellantPct : stats.dpsPropellantPct;
  const lowFuel = launch
    ? launch.activeStage < 4 && propPct < 15
    : Boolean(vehicle?.propellant.lowLevelLight) || propPct < 10;
  const criticalFuel = launch ? launch.activeStage < 4 && propPct < 5 : propPct < 3;
  const fuelColorClass = criticalFuel
    ? "obs-fs-val--crimson"
    : lowFuel
      ? "obs-fs-val--amber"
      : "obs-fs-val--emerald";

  const remainingDeltaVMps = launch
    ? (() => {
        const propKg = Number.isFinite(launch.stagePropellantKg) ? launch.stagePropellantKg : 0;
        const ispSec = Number.isFinite(launch.engineIspSec) ? launch.engineIspSec : 0;
        const mTotal =
          vehicle && Number.isFinite(vehicle.mass.totalMassKg) ? vehicle.mass.totalMassKg : 0;
        if (propKg <= 0 || ispSec <= 0 || mTotal <= 0) {
          return 0;
        }
        const mBurnout = Math.max(1, mTotal - propKg);
        return mTotal > mBurnout ? ispSec * STANDARD_G0 * Math.log(mTotal / mBurnout) : 0;
      })()
    : stats.remainingDeltaVMps;
  const deltaVText = `${Math.round(remainingDeltaVMps)} m/s`;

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

  const qKpa = launch ? launch.aero.dynamicPressurePa / 1000 : 0;
  const launchInVacuum = launch !== null && stats.altitudeM >= 100_000;
  const highQ = launch !== null && !launchInVacuum && qKpa >= 25;
  const launchAzmText = launch
    ? `${Math.round(launch.launchAzimuthDeg).toString().padStart(3, "0")}°`
    : "072°";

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
        {...explain("fs-vel", () => buildFlightStatPopup("VEL", stats, vehicle, launch), "bottom")}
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
        {...explain("fs-alt", () => buildFlightStatPopup("ALT", stats, vehicle, launch), "bottom")}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">ALT</span>
          <span className="obs-fs-val">{formatHudDistance(stats.altitudeM)}</span>
        </div>
        <div className="obs-fs-sub">
          {launch ? (
            launchInVacuum ? (
              <span className="obs-fs-sub-item obs-fs-val--emerald" data-testid="fs-aero-sub">
                VACUUM
              </span>
            ) : (
              <span
                className={`obs-fs-sub-item ${highQ ? "obs-fs-accent--amber" : ""}`}
                data-testid="fs-aero-sub"
              >
                M {launch.aero.machNumber.toFixed(1)} ·{" "}
                {qKpa >= 10 ? Math.round(qKpa) : qKpa.toFixed(1)} kPa
              </span>
            )
          ) : (
            <span className="obs-fs-sub-item">
              <span className="obs-fs-sub-key">AGL</span>{" "}
              {stats.isSurface ? "CONTACT" : vehicle?.radar.rangeLock ? "LR LOCK" : "INERTIAL"}
            </span>
          )}
        </div>
      </div>

      {/* TARGET / DOWNRANGE */}
      <div
        className="obs-fs-cell obs-fs-cell--tgt"
        data-testid="fs-target"
        {...explain("fs-tgt", () => buildFlightStatPopup("TGT", stats, vehicle, launch), "bottom")}
      >
        {launch ? (
          <>
            <div className="obs-fs-row">
              <span className="obs-fs-label">DNR</span>
              <span className="obs-fs-val obs-fs-val--cyan">
                {formatHudDistance(launch.downrangeM)}
              </span>
            </div>
            <div className="obs-fs-sub">
              <span className="obs-fs-sub-item">
                <span className="obs-fs-sub-key">AZM</span> {launchAzmText}
              </span>
              <span
                className={`obs-fs-sub-item ${launch.axialGLoad >= 3.5 ? "obs-fs-accent--amber" : ""}`}
              >
                {launch.axialGLoad.toFixed(1)}G
              </span>
            </div>
          </>
        ) : (
          <>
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
          </>
        )}
      </div>

      {/* THRUST / TWR */}
      <div
        className="obs-fs-cell obs-fs-cell--thrust"
        data-testid="fs-thrust"
        {...explain("fs-thr", () => buildFlightStatPopup("THR", stats, vehicle, launch), "bottom")}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">THR</span>
          <span
            className={`obs-fs-val ${thrustActive ? "obs-fs-val--amber" : "obs-fs-val--muted"}`}
          >
            {thrustDisplayVal} <span className="obs-fs-unit">{thrustDisplayUnit}</span>
          </span>
        </div>
        <div className="obs-fs-sub">
          <span className="obs-fs-sub-item">
            <span className="obs-fs-sub-key">TWR</span>{" "}
            <span className={thrustActive ? "obs-fs-accent--amber" : ""}>
              {effectiveTwr.toFixed(2)}
            </span>
          </span>
        </div>
      </div>

      {/* FUEL / DELTA-V */}
      <div
        className="obs-fs-cell obs-fs-cell--fuel"
        data-testid="fs-fuel"
        {...explain(
          "fs-fuel",
          () => buildFlightStatPopup("FUEL", stats, vehicle, launch),
          "bottom"
        )}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">FUEL</span>
          <span className={`obs-fs-val ${fuelColorClass}`}>
            {propPct.toFixed(1)}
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
        {...explain("fs-orb", () => buildFlightStatPopup("ORB", stats, vehicle, launch), "bottom")}
      >
        {stats.isSurface ? (
          <>
            <div className="obs-fs-row">
              <span className="obs-fs-label">ORB</span>
              <span className="obs-fs-val obs-fs-val--emerald" data-testid="fs-orbit-regime">
                {launch ? "PAD 39A" : "SURFACE"}
              </span>
            </div>
            <div className="obs-fs-sub">
              <span className="obs-fs-sub-item">{launch ? "KSC LC-39A" : "TRANQUILITY BASE"}</span>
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
