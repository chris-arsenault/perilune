import type {
  LaunchVehicleTelemetry,
  MissionEvent,
  VehicleModelId,
  VehicleState6Dof,
} from "../contracts";
import { LmVehicleSection } from "./inspectors/LmVehicleSection";
import { SaturnVVehicleSection } from "./inspectors/SaturnVVehicleSection";

export interface VehicleInspectorProps {
  vehicle: VehicleState6Dof | null;
  events: readonly MissionEvent[];
  activeVehicle?: VehicleModelId;
  launch?: LaunchVehicleTelemetry | null;
}

export function VehicleInspector({
  vehicle,
  events,
  activeVehicle,
  launch = null,
}: VehicleInspectorProps) {
  if (!vehicle) {
    return (
      <div className="obs-empty-state">
        <span>AWAITING 6-DOF VEHICLE TELEMETRY...</span>
      </div>
    );
  }

  const resolvedVehicle: VehicleModelId =
    activeVehicle ?? (launch ? "SATURN_V" : "LM_EAGLE_DESCENT");

  if (resolvedVehicle === "SATURN_V") {
    if (!launch) {
      return (
        <div className="obs-empty-state">
          <span>AWAITING SATURN V LAUNCH TELEMETRY...</span>
        </div>
      );
    }
    return <SaturnVVehicleSection vehicle={vehicle} launch={launch} events={events} />;
  }

  return <LmVehicleSection vehicle={vehicle} events={events} />;
}
