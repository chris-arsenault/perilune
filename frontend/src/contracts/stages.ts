/**
 * Multi-stage mission metadata, vehicle/computer identifiers, and companion-body
 * telemetry contracts for scaling Perilune from Powered Descent across the full
 * Apollo 11 mission (Launch -> TLI -> LOI -> Powered Descent -> Ascent/Rendezvous ->
 * TEI -> Reentry & Splashdown).
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { OperationMode } from "./crew";
import {
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_KSC_FRAME_DESCRIPTOR,
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  type CelestialBodyId,
  type ReferenceFrameDescriptor,
} from "./frames";
import type { Quat, Vec3 } from "./math";
import type { ControlMode, SimScenarioPreset } from "./telemetry";

/** Major Apollo 11 mission stages supported by the Observatory architecture. */
export type MissionStageId =
  | "LAUNCH_TLI"
  | "CISLUNAR_LOI"
  | "POWERED_DESCENT"
  | "LUNAR_ASCENT_RENDEZVOUS"
  | "TEI_REENTRY_SPLASHDOWN";

/** Default mission stage loaded on boot when none is explicitly specified. */
export const DEFAULT_STAGE_ID: MissionStageId = "LAUNCH_TLI";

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
  /** Maximum manual time-warp multiplier permitted for this stage (e.g., 16 in ascent/descent, 1000+ in coast). */
  readonly maxTimeScale: number;
  /** Default control authority mode when switching between `AUTO` and `MANUAL` operation modes. */
  readonly defaultControlMode: Readonly<Record<OperationMode, ControlMode>>;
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
  maxTimeScale: 16,
  defaultControlMode: {
    AUTO: "PGNS_AUTO",
    MANUAL: "P66_ROD",
  },
};

/** Canonical stage descriptor for the Apollo 11 Saturn V Launch to Earth Parking Orbit stage. */
export const LAUNCH_TLI_STAGE: MissionStageDescriptor = {
  id: "LAUNCH_TLI",
  label: "Apollo 11 Saturn V Launch",
  shortLabel: "LAUNCH",
  primaryBody: "EARTH",
  frame: EARTH_KSC_FRAME_DESCRIPTOR,
  activeVehicle: "SATURN_V",
  flightComputer: "LVDC",
  presets: ["FULL_MISSION", "LAUNCH_FULL", "MAX_Q", "STAGING_S1C", "SII_BURN", "ORBIT_INSERT"],
  maxTimeScale: 16,
  defaultControlMode: {
    AUTO: "PGNS_AUTO",
    MANUAL: "MANUAL_DIRECT",
  },
};

/** Canonical stage descriptor for the Apollo 11 TLI, Translunar Coast & Lunar Orbit Insertion stage. */
export const CISLUNAR_LOI_STAGE: MissionStageDescriptor = {
  id: "CISLUNAR_LOI",
  label: "Apollo 11 TLI, Coast & LOI",
  shortLabel: "CISLUNAR",
  primaryBody: "EARTH",
  frame: EARTH_INERTIAL_FRAME_DESCRIPTOR,
  activeVehicle: "CSM_COLUMBIA",
  flightComputer: "CMC_COLOSSUS",
  presets: [
    "TLI_FULL",
    "TLI_BURN",
    "TDE_DOCKING",
    "TRANSLUNAR_COAST",
    "LOI_BURN",
    "LUNAR_ORBIT_DOI",
  ],
  maxTimeScale: 4096,
  defaultControlMode: {
    AUTO: "PGNS_AUTO",
    // The CMC holds the attitude wherever the stick lets go: docking needs that
    MANUAL: "PGNS_ATT_HOLD",
  },
};

/** Canonical stage descriptor for Apollo 11 Stage 4: Lunar Ascent & Rendezvous. */
export const LUNAR_ASCENT_RENDEZVOUS_STAGE: MissionStageDescriptor = {
  id: "LUNAR_ASCENT_RENDEZVOUS",
  label: "Apollo 11 Lunar Ascent & Rendezvous",
  shortLabel: "ASCENT",
  primaryBody: "MOON",
  frame: MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  activeVehicle: "LM_EAGLE_ASCENT",
  flightComputer: "LGC_LUMINARY",
  presets: ["ASCENT_FULL", "ASCENT_LIFTOFF", "CSI_BURN", "TPI_RENDEZVOUS", "LUNAR_DOCKING"],
  maxTimeScale: 1_024,
  defaultControlMode: {
    AUTO: "PGNS_AUTO",
    MANUAL: "MANUAL_DIRECT",
  },
};

/** Canonical stage descriptor for Apollo 11 Stage 5: TEI, Reentry & Splashdown. */
export const TEI_REENTRY_SPLASHDOWN_STAGE: MissionStageDescriptor = {
  id: "TEI_REENTRY_SPLASHDOWN",
  label: "Apollo 11 TEI, Reentry & Splashdown",
  shortLabel: "RETURN",
  primaryBody: "EARTH",
  frame: EARTH_INERTIAL_FRAME_DESCRIPTOR,
  activeVehicle: "CSM_COLUMBIA",
  flightComputer: "CMC_COLOSSUS",
  presets: ["TEI_FULL", "TRANSEARTH_COAST", "SM_JETTISON", "ENTRY_INTERFACE", "CHUTES_SPLASHDOWN"],
  maxTimeScale: 4096,
  defaultControlMode: {
    AUTO: "PGNS_AUTO",
    MANUAL: "MANUAL_DIRECT",
  },
};

export const STAGE_DESCRIPTORS: Readonly<Record<MissionStageId, MissionStageDescriptor>> = {
  LAUNCH_TLI: LAUNCH_TLI_STAGE,
  CISLUNAR_LOI: CISLUNAR_LOI_STAGE,
  POWERED_DESCENT: POWERED_DESCENT_STAGE,
  LUNAR_ASCENT_RENDEZVOUS: LUNAR_ASCENT_RENDEZVOUS_STAGE,
  TEI_REENTRY_SPLASHDOWN: TEI_REENTRY_SPLASHDOWN_STAGE,
};

/** Look up the canonical `MissionStageDescriptor` for a defined mission stage ID. */
export function getStageDescriptor(stageId: MissionStageId): MissionStageDescriptor {
  const descriptor = STAGE_DESCRIPTORS[stageId];
  if (!descriptor) {
    throw new Error(`Mission stage "${stageId}" is not defined in this build.`);
  }
  return descriptor;
}

/** Return the canonical default entry preset (first preset) for a mission stage. */
export function getDefaultPresetForStage(stageId: MissionStageId): SimScenarioPreset {
  const descriptor = getStageDescriptor(stageId);
  const preset = descriptor.presets[0];
  if (!preset) {
    throw new Error(`Mission stage "${stageId}" defines no scenario presets.`);
  }
  return preset;
}
