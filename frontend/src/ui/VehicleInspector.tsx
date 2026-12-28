import type {
  AscentRendezvousTelemetry,
  CislunarTelemetry,
  LaunchVehicleTelemetry,
  LvdcSnapshot,
  MissionContinuityTelemetry,
  MissionEvent,
  MissionStageId,
  ReentryTelemetry,
  VehicleModelId,
  VehicleState6Dof,
} from "../contracts";
import { CmReentryVehicleSection } from "./inspectors/CmReentryVehicleSection";
import { CsmVehicleSection } from "./inspectors/CsmVehicleSection";
import { LmAscentVehicleSection } from "./inspectors/LmAscentVehicleSection";
import { LmVehicleSection } from "./inspectors/LmVehicleSection";
import { SaturnVVehicleSection } from "./inspectors/SaturnVVehicleSection";

export interface VehicleInspectorProps {
  vehicle: VehicleState6Dof | null;
  events: readonly MissionEvent[];
  activeVehicle?: VehicleModelId;
  stageId?: MissionStageId;
  launch?: LaunchVehicleTelemetry | null;
  cislunar?: CislunarTelemetry | null;
  ascent?: AscentRendezvousTelemetry | null;
  reentry?: ReentryTelemetry | null;
  lvdc?: LvdcSnapshot | null;
  mission?: MissionContinuityTelemetry | null;
}

export function VehicleInspector({
  vehicle,
  events,
  activeVehicle,
  stageId,
  launch = null,
  cislunar = null,
  ascent = null,
  reentry = null,
  lvdc = null,
  mission = null,
}: VehicleInspectorProps) {
  if (!vehicle) {
    return (
      <div className="obs-empty-state">
        <span>AWAITING 6-DOF VEHICLE TELEMETRY...</span>
      </div>
    );
  }

  if (stageId === "TEI_REENTRY_SPLASHDOWN" || reentry) {
    if (!reentry) {
      return (
        <div className="obs-empty-state">
          <span>AWAITING CM-107 RETURN &amp; REENTRY TELEMETRY...</span>
        </div>
      );
    }
    return (
      <CmReentryVehicleSection
        vehicle={vehicle}
        reentry={reentry}
        mission={mission}
        events={events}
      />
    );
  }

  const resolvedVehicle: VehicleModelId =
    activeVehicle ??
    (stageId === "LUNAR_ASCENT_RENDEZVOUS" || ascent
      ? "LM_EAGLE_ASCENT"
      : cislunar
        ? "CSM_COLUMBIA"
        : launch
          ? "SATURN_V"
          : "LM_EAGLE_DESCENT");

  if (resolvedVehicle === "SATURN_V") {
    if (!launch) {
      return (
        <div className="obs-empty-state">
          <span>AWAITING SATURN V LAUNCH TELEMETRY...</span>
        </div>
      );
    }
    return (
      <SaturnVVehicleSection
        vehicle={vehicle}
        launch={launch}
        lvdc={lvdc}
        mission={mission}
        events={events}
      />
    );
  }

  if (resolvedVehicle === "CSM_COLUMBIA") {
    if (!cislunar) {
      return (
        <div className="obs-empty-state">
          <span>AWAITING CSM-107 CISLUNAR TELEMETRY...</span>
        </div>
      );
    }
    return (
      <CsmVehicleSection
        vehicle={vehicle}
        cislunar={cislunar}
        lvdc={lvdc}
        mission={mission}
        events={events}
      />
    );
  }

  if (resolvedVehicle === "LM_EAGLE_ASCENT") {
    if (!ascent) {
      return (
        <div className="obs-empty-state">
          <span>AWAITING LM-5 ASCENT &amp; RENDEZVOUS TELEMETRY...</span>
        </div>
      );
    }
    return (
      <LmAscentVehicleSection vehicle={vehicle} ascent={ascent} mission={mission} events={events} />
    );
  }

  return <LmVehicleSection vehicle={vehicle} mission={mission} events={events} />;
}
