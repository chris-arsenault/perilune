import { useMemo } from "react";
import {
  ZERO_VEC3,
  type AscentRendezvousTelemetry,
  type CislunarTelemetry,
  type GuidancePhase,
  type LaunchVehicleTelemetry,
  type MissionStageId,
  type ReentryTelemetry,
  type ReferenceFrameDescriptor,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { formatThrustParts, safeFinite } from "./format";
import { useExplain } from "./observatoryPopupContext";
import {
  computeOrbitalFlightStats,
  formatApsisLabel,
  formatHudDistance,
  formatHudSpeed,
} from "./orbitalStats";
import { buildFlightStatPopup } from "./popupContentTopBar";
import { getStageUiMeta } from "./stageRegistry";

export interface FlightStatsBarProps {
  vehicle: VehicleState6Dof | null;
  targetSiteEnuM?: Vec3;
  frame?: ReferenceFrameDescriptor;
  launch?: LaunchVehicleTelemetry | null;
  cislunar?: CislunarTelemetry | null;
  ascent?: AscentRendezvousTelemetry | null;
  reentry?: ReentryTelemetry | null;
  stageId?: MissionStageId;
  phase?: GuidancePhase;
}

export function FlightStatsBar({
  vehicle,
  targetSiteEnuM = ZERO_VEC3,
  frame,
  launch = null,
  cislunar = null,
  ascent = null,
  reentry = null,
  stageId,
  phase,
}: FlightStatsBarProps) {
  const explain = useExplain();
  const resolvedStageId: MissionStageId =
    stageId ??
    (reentry
      ? "TEI_REENTRY_SPLASHDOWN"
      : ascent
        ? "LUNAR_ASCENT_RENDEZVOUS"
        : cislunar
          ? "CISLUNAR_LOI"
          : launch
            ? "LAUNCH_TLI"
            : "POWERED_DESCENT");
  const stageMeta = getStageUiMeta(resolvedStageId);
  const effectiveFrame = frame ?? stageMeta.descriptor.frame;
  const isRecoveryEnu = effectiveFrame.id === "EARTH_RECOVERY_ENU";
  const stats = useMemo(
    () =>
      vehicle
        ? computeOrbitalFlightStats(
            vehicle,
            targetSiteEnuM,
            effectiveFrame,
            launch,
            cislunar,
            phase,
            ascent,
            reentry
          )
        : null,
    [vehicle, targetSiteEnuM, effectiveFrame, launch, cislunar, phase, ascent, reentry]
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
            <span>{stageMeta.altitudeStandbyLabel}</span>
          </div>
        </div>
        <div className="obs-fs-cell obs-fs-cell--tgt">
          <div className="obs-fs-row">
            <span className="obs-fs-label">
              {stageMeta.capabilities.hasReentry
                ? "HRNT"
                : stageMeta.capabilities.hasCislunar
                  ? "MOON"
                  : stageMeta.capabilities.hasAscent
                    ? "RNG"
                    : stageMeta.capabilities.hasAero
                      ? "DNR"
                      : "TGT"}
            </span>
            <span className="obs-fs-val obs-fs-val--cyan">--- m</span>
          </div>
          <div className="obs-fs-sub">
            <span>{stageMeta.siteStandbyLabel}</span>
          </div>
        </div>
      </section>
    );
  }

  const { propulsion } = stats;
  const thrustActive = propulsion.thrustN > 50;
  const thrustDisplay = formatThrustParts(propulsion.thrustN);
  const propPct = propulsion.propellantPct;
  const lowFuel = reentry
    ? propPct < 15
    : cislunar
      ? propPct < 15
      : ascent
        ? propPct < 15
        : launch
          ? launch.activeStage < 4 && propPct < 15
          : Boolean(vehicle?.propellant.lowLevelLight) || propPct < 10;
  const criticalFuel = reentry
    ? propPct < 5
    : cislunar
      ? propPct < 5
      : ascent
        ? propPct < 5
        : launch
          ? launch.activeStage < 4 && propPct < 5
          : propPct < 3;
  const fuelColorClass = criticalFuel
    ? "obs-fs-val--crimson"
    : lowFuel
      ? "obs-fs-val--amber"
      : "obs-fs-val--emerald";

  const deltaVText = `${Math.round(propulsion.remainingDeltaVMps)} m/s`;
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

  const cislunarInMoonSoi = cislunar?.dominantBody === "MOON";
  const cislunarHasPerilune = cislunar !== null && cislunar.lunarPeriluneAltM !== null;
  const cislunarInTde =
    cislunar !== null && cislunar.stackConfig === "CSM_FREE_TDE" && !cislunar.lmDocked;

  const reentryGLoad = reentry ? safeFinite(reentry.gLoad, 0) : 0;
  const reentryMach = reentry ? safeFinite(reentry.machNumber, 0) : 0;
  const reentryTempK = reentry ? Math.round(safeFinite(reentry.heatShieldTempK, 300)) : 300;
  const reentryGammaDeg = reentry ? safeFinite(reentry.flightPathAngleDeg, 0) : 0;
  const reentryUnderChutes = Boolean(reentry?.drogueDeployed || reentry?.mainChutesDeployed);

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
        {...explain(
          "fs-vel",
          () =>
            buildFlightStatPopup(
              "VEL",
              stats,
              vehicle,
              launch,
              cislunar,
              ascent,
              reentry,
              isRecoveryEnu
            ),
          "bottom"
        )}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">VEL</span>
          <span className="obs-fs-val obs-fs-val--cyan">
            {formatHudSpeed(stats.surfaceSpeedMps)} <span className="obs-fs-unit">m/s</span>
          </span>
        </div>
        <div className="obs-fs-sub">
          {reentry && isRecoveryEnu && reentryUnderChutes && !reentry.splashedDown ? (
            <>
              <span className="obs-fs-sub-item obs-fs-val--emerald" data-testid="fs-chute-sink">
                <span className="obs-fs-sub-key">SINK</span>{" "}
                {formatHudSpeed(stats.verticalSpeedMps, true)}
              </span>
              <span className="obs-fs-sub-item">
                {reentry.mainChutesDeployed ? "3× MAINS" : "DROGUES"}
              </span>
            </>
          ) : (
            <>
              <span className="obs-fs-sub-item">
                <span className="obs-fs-sub-key">V↓</span>{" "}
                {formatHudSpeed(stats.verticalSpeedMps, true)}
              </span>
              <span className="obs-fs-sub-item">
                <span className="obs-fs-sub-key">V→</span>{" "}
                {formatHudSpeed(stats.horizontalSpeedMps)}
              </span>
            </>
          )}
        </div>
      </div>

      {/* ALTITUDE */}
      <div
        className="obs-fs-cell obs-fs-cell--alt"
        data-testid="fs-altitude"
        {...explain(
          "fs-alt",
          () =>
            buildFlightStatPopup(
              "ALT",
              stats,
              vehicle,
              launch,
              cislunar,
              ascent,
              reentry,
              isRecoveryEnu
            ),
          "bottom"
        )}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">ALT</span>
          <span className="obs-fs-val">{formatHudDistance(stats.altitudeM)}</span>
        </div>
        <div className="obs-fs-sub">
          {reentry ? (
            isRecoveryEnu ? (
              <span
                className={`obs-fs-sub-item ${
                  reentry.commBlackout
                    ? "obs-fs-val--crimson"
                    : reentryTempK >= 700
                      ? "obs-fs-accent--amber"
                      : reentry.splashedDown
                        ? "obs-fs-val--emerald"
                        : "obs-fs-val--cyan"
                }`}
                data-testid="fs-reentry-alt-sub"
              >
                {reentry.splashedDown
                  ? "PACIFIC"
                  : reentry.commBlackout
                    ? `${reentryTempK}K · BLKOUT`
                    : `AVCOAT ${reentryTempK} K`}
              </span>
            ) : (
              <span className="obs-fs-sub-item obs-fs-val--cyan" data-testid="fs-reentry-alt-sub">
                EARTH · γ {reentryGammaDeg.toFixed(1)}°
              </span>
            )
          ) : ascent ? (
            <span
              className={`obs-fs-sub-item ${ascent.radarLocked || ascent.docked ? "obs-fs-val--emerald" : "obs-fs-val--cyan"}`}
              data-testid="fs-ascent-alt-sub"
            >
              {stats.isSurface ? "PAD STAY" : ascent.radarLocked ? "MOON · RR" : "MOON ALT"}
            </span>
          ) : cislunar ? (
            <>
              <span
                className={`obs-fs-sub-item ${cislunarInMoonSoi ? "obs-fs-val--emerald" : "obs-fs-val--cyan"}`}
                data-testid="fs-soi-alt-sub"
              >
                {cislunarInMoonSoi ? "MOON ALT" : "EARTH ALT"}
              </span>
              {cislunar.losBehindMoon && (
                <span className="obs-fs-sub-item obs-fs-val--crimson" data-testid="fs-los-badge">
                  LOS
                </span>
              )}
            </>
          ) : launch ? (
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

      {/* TARGET / DOWNRANGE / MOON RANGE / USS HORNET */}
      <div
        className="obs-fs-cell obs-fs-cell--tgt"
        data-testid="fs-target"
        {...explain(
          "fs-tgt",
          () =>
            buildFlightStatPopup(
              "TGT",
              stats,
              vehicle,
              launch,
              cislunar,
              ascent,
              reentry,
              isRecoveryEnu
            ),
          "bottom"
        )}
      >
        {reentry ? (
          isRecoveryEnu || reentry.smJettisoned ? (
            <>
              <div className="obs-fs-row">
                <span className="obs-fs-label">HRNT</span>
                <span
                  className={`obs-fs-val ${reentry.splashedDown ? "obs-fs-val--emerald" : "obs-fs-val--cyan"}`}
                  data-testid="fs-hornet-range"
                >
                  {formatHudDistance(reentry.rangeToHornetM)}
                </span>
              </div>
              <div className="obs-fs-sub">
                <span
                  className={`obs-fs-sub-item ${reentryGLoad >= 4.0 ? "obs-fs-accent--amber" : ""}`}
                  data-testid="fs-reentry-aero"
                >
                  M {reentryMach.toFixed(1)} · {reentryGLoad.toFixed(1)}G
                </span>
              </div>
            </>
          ) : (
            <>
              <div className="obs-fs-row">
                <span className="obs-fs-label">ERTH</span>
                <span className="obs-fs-val obs-fs-val--cyan" data-testid="fs-earth-range">
                  {formatHudDistance(reentry.earthDistanceM)}
                </span>
              </div>
              <div className="obs-fs-sub">
                <span className="obs-fs-sub-item" data-testid="fs-reentry-gamma">
                  <span className="obs-fs-sub-key">γ</span> {reentryGammaDeg.toFixed(2)}°
                </span>
              </div>
            </>
          )
        ) : ascent ? (
          <>
            <div className="obs-fs-row">
              <span className="obs-fs-label">RNG</span>
              <span
                className={`obs-fs-val ${ascent.docked ? "obs-fs-val--emerald" : ascent.csmRangeM < 250 ? "obs-fs-val--amber" : "obs-fs-val--cyan"}`}
                data-testid="fs-csm-range"
              >
                {ascent.docked ? "DOCKED" : formatHudDistance(ascent.csmRangeM)}
              </span>
            </div>
            <div className="obs-fs-sub">
              <span className="obs-fs-sub-item" data-testid="fs-csm-cls">
                <span className="obs-fs-sub-key">CLS</span>{" "}
                {formatHudSpeed(ascent.csmRangeRateMps, true)} m/s
              </span>
            </div>
          </>
        ) : cislunar ? (
          cislunarInTde ? (
            <>
              <div className="obs-fs-row">
                <span className="obs-fs-label">DOCK</span>
                <span className="obs-fs-val obs-fs-val--amber">
                  {formatHudDistance(cislunar.dockingRangeM)}
                </span>
              </div>
              <div className="obs-fs-sub">
                <span className="obs-fs-sub-item">
                  <span className="obs-fs-sub-key">CLS</span>{" "}
                  {cislunar.dockingClosureMps.toFixed(2)} m/s
                </span>
              </div>
            </>
          ) : cislunarHasPerilune ? (
            <>
              <div className="obs-fs-row">
                <span className="obs-fs-label">PERI</span>
                <span className="obs-fs-val obs-fs-val--emerald">
                  {formatHudDistance(cislunar.lunarPeriluneAltM!)}
                </span>
              </div>
              <div className="obs-fs-sub">
                <span className="obs-fs-sub-item">
                  <span className="obs-fs-sub-key">MOON</span>{" "}
                  {formatHudDistance(cislunar.moonDistanceM)}
                </span>
              </div>
            </>
          ) : (
            <>
              <div className="obs-fs-row">
                <span className="obs-fs-label">MOON</span>
                <span className="obs-fs-val obs-fs-val--cyan">
                  {formatHudDistance(cislunar.moonDistanceM)}
                </span>
              </div>
              <div className="obs-fs-sub">
                <span className="obs-fs-sub-item">
                  <span className="obs-fs-sub-key">RNG</span>{" "}
                  {cislunarInMoonSoi ? "LUNAR SOI" : "EARTH SOI"}
                </span>
              </div>
            </>
          )
        ) : launch ? (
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

      {/* THRUST / TWR / VGO / G-LOAD */}
      <div
        className="obs-fs-cell obs-fs-cell--thrust"
        data-testid="fs-thrust"
        {...explain(
          "fs-thr",
          () =>
            buildFlightStatPopup(
              "THR",
              stats,
              vehicle,
              launch,
              cislunar,
              ascent,
              reentry,
              isRecoveryEnu
            ),
          "bottom"
        )}
      >
        {reentry && isRecoveryEnu ? (
          <>
            <div className="obs-fs-row">
              <span className="obs-fs-label">G-LD</span>
              <span
                className={`obs-fs-val ${
                  reentryGLoad >= 5.0
                    ? "obs-fs-val--crimson"
                    : reentryGLoad >= 1.5
                      ? "obs-fs-val--amber"
                      : "obs-fs-val--emerald"
                }`}
                data-testid="fs-reentry-gload"
              >
                {reentryGLoad.toFixed(2)} <span className="obs-fs-unit">G</span>
              </span>
            </div>
            <div className="obs-fs-sub">
              <span className="obs-fs-sub-item">
                <span className="obs-fs-sub-key">PK</span>{" "}
                {safeFinite(reentry.peakGLoad, 0).toFixed(1)}G
              </span>
              <span className="obs-fs-sub-item" data-testid="fs-reentry-gload-tag">
                {reentry.splashedDown
                  ? "SPLSH"
                  : reentry.mainChutesDeployed
                    ? "MAINS"
                    : reentry.drogueDeployed
                      ? "DRG"
                      : propulsion.thrustN > 50
                        ? "RCS"
                        : "LIFT"}
              </span>
            </div>
          </>
        ) : (
          <>
            <div className="obs-fs-row">
              <span className="obs-fs-label">THR</span>
              <span
                className={`obs-fs-val ${thrustActive ? "obs-fs-val--amber" : "obs-fs-val--muted"}`}
              >
                {thrustDisplay.value} <span className="obs-fs-unit">{thrustDisplay.unit}</span>
              </span>
            </div>
            <div className="obs-fs-sub">
              {reentry && Number.isFinite(reentry.teiVgoMps) && reentry.teiVgoMps > 0.5 ? (
                <span className="obs-fs-sub-item" data-testid="fs-vgo">
                  <span className="obs-fs-sub-key">VGO</span>{" "}
                  <span className={thrustActive ? "obs-fs-accent--amber" : ""}>
                    {Math.round(reentry.teiVgoMps)} m/s
                  </span>
                </span>
              ) : ascent &&
                Number.isFinite(ascent.velocityToGoMps) &&
                ascent.velocityToGoMps > 0.5 ? (
                <span className="obs-fs-sub-item" data-testid="fs-vgo">
                  <span className="obs-fs-sub-key">VGO</span>{" "}
                  <span className={thrustActive ? "obs-fs-accent--amber" : ""}>
                    {Math.round(ascent.velocityToGoMps)} m/s
                  </span>
                </span>
              ) : cislunar && cislunar.vgoMps > 0.5 ? (
                <span className="obs-fs-sub-item" data-testid="fs-vgo">
                  <span className="obs-fs-sub-key">VGO</span>{" "}
                  <span className={thrustActive ? "obs-fs-accent--amber" : ""}>
                    {Math.round(cislunar.vgoMps)} m/s
                  </span>
                </span>
              ) : (
                <span className="obs-fs-sub-item">
                  <span className="obs-fs-sub-key">TWR</span>{" "}
                  <span className={thrustActive ? "obs-fs-accent--amber" : ""}>
                    {propulsion.localTwr.toFixed(2)}
                  </span>
                </span>
              )}
            </div>
          </>
        )}
      </div>

      {/* FUEL / DELTA-V */}
      <div
        className="obs-fs-cell obs-fs-cell--fuel"
        data-testid="fs-fuel"
        {...explain(
          "fs-fuel",
          () =>
            buildFlightStatPopup(
              "FUEL",
              stats,
              vehicle,
              launch,
              cislunar,
              ascent,
              reentry,
              isRecoveryEnu
            ),
          "bottom"
        )}
      >
        <div className="obs-fs-row">
          <span className="obs-fs-label">{reentry?.smJettisoned ? "RCS" : "FUEL"}</span>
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
        {...explain(
          "fs-orb",
          () =>
            buildFlightStatPopup(
              "ORB",
              stats,
              vehicle,
              launch,
              cislunar,
              ascent,
              reentry,
              isRecoveryEnu
            ),
          "bottom"
        )}
      >
        {stats.isSurface ? (
          <>
            <div className="obs-fs-row">
              <span className="obs-fs-label">ORB</span>
              <span className="obs-fs-val obs-fs-val--emerald" data-testid="fs-orbit-regime">
                {reentry ? "PACIFIC" : launch ? "PAD 39A" : "SURFACE"}
              </span>
            </div>
            <div className="obs-fs-sub">
              <span className="obs-fs-sub-item">
                {reentry ? "USS HORNET CV-12" : launch ? "KSC LC-39A" : "TRANQUILITY BASE"}
              </span>
            </div>
          </>
        ) : reentry && isRecoveryEnu ? (
          <>
            <div className="obs-fs-row">
              <span className="obs-fs-label">ENT</span>
              <span
                className={`obs-fs-val ${
                  reentry.commBlackout
                    ? "obs-fs-val--crimson"
                    : reentry.mainChutesDeployed
                      ? "obs-fs-val--emerald"
                      : "obs-fs-val--amber"
                }`}
                data-testid="fs-entry-regime"
              >
                {reentry.mainChutesDeployed
                  ? "3× MAINS"
                  : reentry.drogueDeployed
                    ? "DROGUES"
                    : `M ${reentryMach.toFixed(1)}`}
              </span>
            </div>
            <div className="obs-fs-sub">
              <span className="obs-fs-sub-item" data-testid="fs-entry-ld">
                <span className="obs-fs-sub-key">L/D</span>{" "}
                {safeFinite(reentry.liftToDrag, 0).toFixed(2)} · {reentryTempK} K
              </span>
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
              {cislunar ? (
                <span className="obs-fs-sub-item" data-testid="fs-inc">
                  <span className="obs-fs-sub-key">{cislunarInMoonSoi ? "MCI" : "ECI"}</span>{" "}
                  {incText}
                </span>
              ) : (
                <span className="obs-fs-sub-item" data-testid="fs-inc">
                  <span className="obs-fs-sub-key">INC</span> {incText}
                </span>
              )}
            </div>
          </>
        )}
      </div>
    </section>
  );
}
