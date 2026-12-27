/**
 * Multi-stage mission metadata, vehicle/computer identifiers, and companion-body
 * telemetry contracts for scaling Perilune from Powered Descent across the full
 * Apollo 11 mission (Launch -> TLI -> LOI -> Powered Descent -> Ascent/Rendezvous ->
 * TEI -> Reentry & Splashdown).
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  EARTH_KSC_FRAME_DESCRIPTOR,
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  type CelestialBodyId,
  type ReferenceFrameDescriptor,
} from "./frames";
import type { Quat, Vec3 } from "./math";
import type { SimScenarioPreset } from "./telemetry";

/** Major Apollo 11 mission stages supported by the Observatory architecture. */
export type MissionStageId =
  | "LAUNCH_TLI"
  | "CISLUNAR_LOI"
  | "POWERED_DESCENT"
  | "LUNAR_ASCENT_RENDEZVOUS"
  | "TEI_REENTRY_SPLASHDOWN";

/** Physical spacecraft stack / vehicle model simulated in a stage. */
export type VehicleModelId = "SATURN_V" | "CSM_COLUMBIA" | "LM_EAGLE_DESCENT" | "LM_EAGLE_ASCENT";

/** Onboard flight computer driving closed-loop guidance in a stage. */
export type FlightComputerId = "LVDC" | "CMC_COLOSSUS" | "LGC_LUMINARY";

/** Static + active metadata describing the currently loaded mission stage. */
export interface MissionStageDescriptor {
  readonly id: MissionStageId;
  readonly label: string;
  readonly shortLabel: string;
  readonly primaryBody: CelestialBodyId;
  readonly frame: ReferenceFrameDescriptor;
  readonly activeVehicle: VehicleModelId;
  readonly flightComputer: FlightComputerId;
  readonly presets: readonly SimScenarioPreset[];
}

/**
 * Secondary / companion spacecraft state in the active reference frame (e.g., CSM Columbia
 * orbiting overhead during Lunar Ascent & Rendezvous, or the separated Descent Stage
 * left behind on Tranquility Base after staging).
 */
export interface CompanionBodyState {
  readonly id: string;
  readonly label: string;
  readonly vehicleModel: VehicleModelId;
  readonly positionM: Vec3;
  readonly velocityMps: Vec3;
  readonly attitude: Quat;
  /** True if currently docked / structurally mated to the primary vehicle. */
  readonly docked: boolean;
}

/** Canonical stage descriptor for the active Powered Descent vertical slice. */
export const POWERED_DESCENT_STAGE: MissionStageDescriptor = {
  id: "POWERED_DESCENT",
  label: "Apollo 11 Powered Descent",
  shortLabel: "DESCENT",
  primaryBody: "MOON",
  frame: MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  activeVehicle: "LM_EAGLE_DESCENT",
  flightComputer: "LGC_LUMINARY",
  presets: ["PDI_FULL", "ALARM_1202", "HIGH_GATE_P64", "LOW_GATE_P66", "FINAL_HOVER"],
};

/** Canonical stage descriptor for the Apollo 11 Saturn V Launch to Earth Parking Orbit stage. */
export const LAUNCH_TLI_STAGE: MissionStageDescriptor = {
  id: "LAUNCH_TLI",
  label: "Apollo 11 Saturn V Launch",
  shortLabel: "LAUNCH",
  primaryBody: "EARTH",
  frame: EARTH_KSC_FRAME_DESCRIPTOR,
  activeVehicle: "SATURN_V",
  flightComputer: "CMC_COLOSSUS",
  presets: ["LAUNCH_FULL", "MAX_Q", "STAGING_S1C", "SII_BURN", "ORBIT_INSERT"],
};
