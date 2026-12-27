/**
 * Multi-stage Simulation Director & Stage Registry.
 *
 * Allows the Web Worker and headless tests to instantiate any registered Apollo 11
 * mission stage through one uniform `MissionStageController` interface. Currently
 * registers `POWERED_DESCENT` (`MissionSimulation`); future stages (Lunar Ascent &
 * Rendezvous, Saturn V Launch, Cislunar/Reentry) register alongside it cleanly.
 */

import {
  CISLUNAR_LOI_STAGE,
  DEFAULT_STAGE_ID,
  getDefaultPresetForStage,
  LAUNCH_TLI_STAGE,
  POWERED_DESCENT_STAGE,
  type AgcRomImage,
  type MissionStageDescriptor,
  type MissionStageId,
  type ObservatorySnapshot,
  type PerturbationConfig,
  type SimCommand,
  type SimScenarioPreset,
  type TerrainPatchMeta,
} from "../contracts";
import { CislunarSimulation } from "./cislunarSimulation";
import { LaunchSimulation } from "./launchSimulation";
import { MissionSimulation } from "./missionSimulation";

/** Uniform lifecycle contract implemented by every mission stage controller. */
export interface MissionStageController {
  readonly stage: MissionStageDescriptor;
  readonly rom: AgcRomImage;
  readonly terrainMeta: TerrainPatchMeta | null;
  loadPreset(preset: SimScenarioPreset): ObservatorySnapshot;
  handleCommand(cmd: SimCommand): ObservatorySnapshot;
  stepSingleInstruction(): ObservatorySnapshot;
  step(dtSec: number): ObservatorySnapshot;
  getSnapshot(): ObservatorySnapshot;
  isPaused(): boolean;
  getTimeScale(): number;
}

export type StageControllerFactory = (
  preset?: SimScenarioPreset,
  perturbations?: Partial<PerturbationConfig>
) => MissionStageController;

interface StageRegistration {
  readonly descriptor: MissionStageDescriptor;
  readonly create: StageControllerFactory;
}

const STAGE_REGISTRY: ReadonlyMap<MissionStageId, StageRegistration> = new Map([
  [
    "LAUNCH_TLI",
    {
      descriptor: LAUNCH_TLI_STAGE,
      create: (preset, perturbations) => new LaunchSimulation(preset, perturbations),
    },
  ],
  [
    "CISLUNAR_LOI",
    {
      descriptor: CISLUNAR_LOI_STAGE,
      create: (preset, perturbations) => new CislunarSimulation(preset, perturbations),
    },
  ],
  [
    "POWERED_DESCENT",
    {
      descriptor: POWERED_DESCENT_STAGE,
      create: (preset, perturbations) => new MissionSimulation(preset, perturbations),
    },
  ],
]);

/** List descriptors for all mission stages currently registered in this build. */
export function listRegisteredStages(): readonly MissionStageDescriptor[] {
  return Array.from(STAGE_REGISTRY.values(), (entry) => entry.descriptor);
}

/** Instantiate a stage controller by ID (defaults to `DEFAULT_STAGE_ID`). */
export function createStageController(
  stageId: MissionStageId = DEFAULT_STAGE_ID,
  preset?: SimScenarioPreset,
  perturbations?: Partial<PerturbationConfig>
): MissionStageController {
  const reg = STAGE_REGISTRY.get(stageId);
  if (!reg) {
    throw new Error(`Mission stage "${stageId}" is not registered in this build.`);
  }
  const resolvedPreset = preset ?? getDefaultPresetForStage(stageId);
  return reg.create(resolvedPreset, perturbations);
}
