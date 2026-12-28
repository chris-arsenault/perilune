import type {
  CislunarTelemetry,
  LaunchVehicleTelemetry,
  LvdcSnapshot,
  MissionContinuityTelemetry,
  MissionEvent,
  VehicleModelId,
  VehicleState6Dof,
} from "../contracts";
import { CsmVehicleSection } from "./inspectors/CsmVehicleSection";
import { LmVehicleSection } from "./inspectors/LmVehicleSection";
import { SaturnVVehicleSection } from "./inspectors/SaturnVVehicleSection";

export interface VehicleInspectorProps {
  vehicle: VehicleState6Dof | null;
  events: readonly MissionEvent[];
  activeVehicle?: VehicleModelId;
  launch?: LaunchVehicleTelemetry | null;
  cislunar?: CislunarTelemetry | null;
  lvdc?: LvdcSnapshot | null;
  mission?: MissionContinuityTelemetry | null;
}

export function VehicleInspector({
  vehicle,
  events,
  activeVehicle,
  launch = null,
  cislunar = null,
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

  const resolvedVehicle: VehicleModelId =
    activeVehicle ?? (cislunar ? "CSM_COLUMBIA" : launch ? "SATURN_V" : "LM_EAGLE_DESCENT");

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

  return <LmVehicleSection vehicle={vehicle} mission={mission} events={events} />;
}
