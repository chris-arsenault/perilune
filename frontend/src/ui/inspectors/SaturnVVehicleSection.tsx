import {
  EARTH_BODY,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  type LaunchVehicleTelemetry,
  type LvdcSnapshot,
  type MissionContinuityTelemetry,
  type MissionEvent,
  type SaturnVStageIndex,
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
import { resolveActivePropulsion } from "../orbitalStats";
import {
  buildSaturnAeroPopup,
  buildSaturnMassPopup,
  buildSaturnStagingPopup,
  buildSaturnTvcPopup,
} from "../popupContentInspectors";
import { buildLvdcAuthorityPopup } from "../popupContentTopBar";
import { GimbalCrosshairSvg } from "./GimbalCrosshairSvg";
import { MissionContinuitySection } from "./MissionContinuitySection";
import { MissionEventLog } from "./MissionEventLog";

export interface SaturnVVehicleSectionProps {
  vehicle: VehicleState6Dof;
  launch: LaunchVehicleTelemetry;
  lvdc?: LvdcSnapshot | null;
  mission?: MissionContinuityTelemetry | null;
  events: readonly MissionEvent[];
}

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

export function SaturnVVehicleSection({
  vehicle,
  launch,
  lvdc = null,
  mission = null,
  events,
}: SaturnVVehicleSectionProps) {
  const explain = useExplain();
  const isCmcBackup = lvdc?.authority === "CMC_BACKUP";
  const flightComputerLabel = isCmcBackup ? "CMC BACKUP" : "LVDC PRIMARY";
  const flightComputerTone = isCmcBackup ? "amber" : "cyan";
  const { mass } = vehicle;
  const { aero } = launch;
  const propulsion = resolveActivePropulsion(vehicle, launch, EARTH_BODY.surfaceGravityMps2);
  const stagePropPct = propulsion.propellantPct;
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
  const thrustActive = propulsion.thrustN > 500;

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
          className="obs-kv-group"
          {...explain(
            "saturn-flight-computer",
            () => buildLvdcAuthorityPopup(lvdc, "LAUNCH_TLI"),
            "left"
          )}
        >
          <div className="obs-kv">
            <span>FLIGHT COMPUTER</span>
            <span
              className={`obs-pill obs-pill--${flightComputerTone}`}
              data-testid="saturn-flight-computer-pill"
            >
              {flightComputerLabel}
            </span>
          </div>
        </div>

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
          <span className={`obs-flag ${launch.centerEngineCutoff ? "is-on obs-flag--amber" : ""}`}>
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
            <strong className="obs-txt-cyan">M {safeFinite(aero.machNumber, 0).toFixed(2)}</strong>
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
            {propulsion.statusTag}
          </span>
        </header>

        <div className="obs-mass-split">
          <div
            className="obs-kv-group"
            {...explain("saturn-tvc-metrics", () => buildSaturnTvcPopup("METRICS", launch), "left")}
          >
            <div className="obs-kv">
              <span>THRUST</span>
              <span className="obs-val obs-txt-amber">{formatThrust(propulsion.thrustN)}</span>
            </div>
            <div className="obs-kv">
              <span>Isp</span>
              <span className="obs-val">{propulsion.ispSec.toFixed(0)} s</span>
            </div>
            <div className="obs-kv">
              <span>STAGE PROP</span>
              <span className="obs-val obs-txt-emerald">
                {stagePropPct.toFixed(1)}% ({formatMass(propulsion.propellantKg)})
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

          <GimbalCrosshairSvg
            title={`TVC ±${tvcMaxDeg.toFixed(1)}°`}
            ariaLabel="Saturn V TVC Gimbal Crosshair"
            xDeg={tvcYawDeg}
            yDeg={tvcPitchDeg}
            maxDeg={tvcMaxDeg}
            showRadiusCircle
            showVectorLine
            footerText={`${formatSigned(tvcPitchDeg, 1)}°,${formatSigned(tvcYawDeg, 1)}°`}
            testId="saturn-tvc-crosshair"
            explainProps={explain(
              "saturn-tvc-gimbal",
              () => buildSaturnTvcPopup("GIMBAL", launch),
              "left"
            )}
          />
        </div>
      </section>

      {/* Stack Mass, CG & Inertia Tensor */}
      <section className="obs-subpanel" aria-label="Saturn V Mass, CG and Inertia Tensor">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">STACK MASS, CG &amp; INERTIA</span>
          <span className="obs-micro-tag">{formatMass(mass.totalMassKg)}</span>
        </header>

        <div
          className="obs-kv-group"
          data-testid="saturn-mass-cg"
          {...explain("saturn-mass-cg", () => buildSaturnMassPopup(vehicle, launch), "left")}
        >
          <div className="obs-kv">
            <span>TOTAL STACK MASS</span>
            <span className="obs-val">{formatMass(mass.totalMassKg)}</span>
          </div>
          <div className="obs-kv">
            <span>STAGE DRY + UPPER</span>
            <span className="obs-val">{formatMass(mass.dryMassKg)}</span>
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
              {formatDistance(vehicle.altitudeM)} · {formatSpeed(vehicle.verticalSpeedMps, true)} ·{" "}
              {formatSpeed(vehicle.horizontalSpeedMps)}
            </span>
          </div>
        </div>
      </section>

      {mission && <MissionContinuitySection mission={mission} />}

      <MissionEventLog events={events} />
    </div>
  );
}
