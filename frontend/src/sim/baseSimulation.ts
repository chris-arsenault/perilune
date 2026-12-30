/**
 * Abstract base simulation controller implementing `MissionStageController` for all
 * closed-loop Apollo 11 mission stages.
 *
 * Owns deterministic fixed-tick residual stepping (`FIXED_TICK_SEC = 0.025 s`),
 * fractional AGC MCT carry advancement, common `SimCommand` dispatch, DSKY keypress
 * tracking, pause/time-scale/operation-mode state, and wall-clock perf timing.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  AGC_MCT_SEC,
  type AgcRomImage,
  type ControlMode,
  type CrewSwitchId,
  type CrewKeypress,
  type DskyKey,
  type MissionEvent,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type SimCommand,
  type SimPerfStats,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type VehicleState6Dof,
} from "../contracts";
import { clamp } from "../physics";
import { CENTRED, type CockpitSwitches } from "./agcInterfaceBase";
import type { MissionStageController } from "./stageDirector";

/** 40 Hz deterministic closed-loop tick (1/4 of 100 ms T5RUPT, 1x of 25 ms TIME6). */
export const FIXED_TICK_SEC = 0.025;

/** Minimal computer harness contract required by `BaseStageSimulation`. */
export interface StageComputerHandle {
  readonly switches: CockpitSwitches;
  advanceMcts(mcts: number): { mctsAdvanced: number };
  stepSingleInstruction(): { mctCost: number };
  /** Press a key and give the MCTs run while it was read. */
  pressDskyKey(key: DskyKey): number;
  pushDiscretes(vehicle: VehicleState6Dof): void;
}

/** Stage-specific commands delegated to subclasses via `handleStageCommand`. */
export type StageSpecificCommand = Extract<
  SimCommand,
  { type: "INJECT_RR_OVERLOAD" | "REDESIGNATE_LPD" | "ROD_CLICK" | "ENGAGE_P66" | "SEPARATE_SM" }
>;

export abstract class BaseStageSimulation implements MissionStageController {
  public abstract readonly stage: MissionStageDescriptor;
  public abstract readonly rom: AgcRomImage;
  public abstract readonly terrainMeta: TerrainPatchMeta | null;

  protected operationMode: OperationMode = "AUTO";
  protected paused = false;
  protected timeScale = 1;
  protected autoTimeScale = true;
  protected lastKeypress: CrewKeypress | null = null;
  protected keypressSeq = 0;

  // Exact fixed-timestep and fractional MCT accumulators to keep CPU & physics deterministic
  protected tickResidualSec = 0;
  protected mctResidual = 0;

  protected perf: SimPerfStats = { stepMs: 0, agcCyclesPerStep: 0, fpsTarget: 60 };

  public abstract loadPreset(preset: SimScenarioPreset): ObservatorySnapshot;
  public abstract getSnapshot(): ObservatorySnapshot;

  protected abstract getComputer(): StageComputerHandle;
  protected abstract getActiveVehicle(): VehicleState6Dof;
  protected abstract getCurrentPreset(): SimScenarioPreset;
  protected abstract setPerturbations(perturbations: Partial<PerturbationConfig>): void;
  protected abstract stepClosedLoopTick(dtSec: number): number;
  protected abstract observe(): void;
  protected abstract refreshAutoTimeScale(): void;
  protected abstract recordEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void;

  /** Optional hook invoked when switching between `AUTO` and `MANUAL` operation modes. */
  protected onOperationModeChanged(_mode: OperationMode): void {
    // Subclasses with automated crews override as needed.
  }

  /** Optional hook for stage-specific commands (e.g. Powered Descent LPD/ROD/RR overload). */
  protected handleStageCommand(_cmd: StageSpecificCommand, _by: CrewKeypress["by"]): void {
    // No-op in stages that do not implement these commands.
  }

  /** Optional hook for a guarded panel switch. */
  protected operateSwitch(_id: CrewSwitchId): void {
    // No-op in stages without these switches.
  }

  /** Dispatch a command from the UI/caller and return the updated snapshot. */
  public handleCommand(cmd: SimCommand): ObservatorySnapshot {
    this.executeCommand(cmd, "USER");
    return this.getSnapshot();
  }

  /** Execute a `SimCommand` originating from either the user or an automated crew. */
  protected executeCommand(cmd: SimCommand, by: CrewKeypress["by"]): void {
    switch (cmd.type) {
      case "INIT":
        this.autoTimeScale = true;
        if (cmd.perturbations) {
          this.setPerturbations(cmd.perturbations);
        }
        this.loadPreset(cmd.preset ?? this.getCurrentPreset());
        return;

      case "LOAD_STAGE":
        if (cmd.stageId === this.stage.id) {
          this.loadPreset(cmd.preset ?? this.getCurrentPreset());
        }
        return;

      case "LOAD_PRESET":
        this.loadPreset(cmd.preset);
        return;

      case "SET_PAUSED":
        this.paused = cmd.paused;
        return;

      case "SET_TIME_SCALE":
        this.autoTimeScale = false;
        this.timeScale = clamp(cmd.timeScale, 0.1, this.stage.maxTimeScale);
        return;

      case "SET_AUTO_TIME_SCALE":
        this.autoTimeScale = cmd.enabled;
        this.refreshAutoTimeScale();
        return;

      case "STEP_SINGLE_CYCLE":
        this.advanceSingleInstruction();
        return;

      case "STEP_FRAME":
        this.advanceTime(cmd.dtSec > 0 ? Math.max(cmd.dtSec, FIXED_TICK_SEC) : 0);
        return;

      case "DSKY_KEY":
        this.pressDskyKey(cmd.key, by);
        this.refreshAutoTimeScale();
        return;

      case "SET_OPERATION_MODE":
        this.setOperationMode(cmd.mode);
        return;

      case "SET_CONTROL_MODE":
        this.setControlMode(cmd.mode);
        return;

      case "SET_MANUAL_INPUT": {
        const computer = this.getComputer();
        Object.assign(computer.switches.input, cmd.input);
        computer.pushDiscretes(this.getActiveVehicle());
        return;
      }

      case "SET_TRANSLATION": {
        const computer = this.getComputer();
        computer.switches.translation = cmd.translation;
        computer.pushDiscretes(this.getActiveVehicle());
        return;
      }

      case "OPERATE_SWITCH":
        this.operateSwitch(cmd.switch);
        return;

      case "SET_PERTURBATIONS":
        this.setPerturbations(cmd.perturbations);
        return;

      case "ENGINE_STOP": {
        const computer = this.getComputer();
        if (cmd.pressed === false) {
          if (!this.engineStopReleases() || !computer.switches.input.engineStop) return;
          computer.switches.input.engineStop = false;
          computer.pushDiscretes(this.getActiveVehicle());
          this.recordEvent("PROP", "info", "ENGINE STOP RELEASED", "The button is out again.");
          return;
        }
        computer.switches.input.engineStop = true;
        computer.pushDiscretes(this.getActiveVehicle());
        this.recordEvent("PROP", "warn", "ENGINE STOP", "Crew asserted Engine Stop discrete.");
        return;
      }

      case "INJECT_RR_OVERLOAD":
      case "REDESIGNATE_LPD":
      case "ROD_CLICK":
      case "ENGAGE_P66":
      case "SEPARATE_SM":
        this.handleStageCommand(cmd, by);
        return;
    }
  }

  /** Advance the AGC by exactly one instruction (for the cycle inspector). */
  public stepSingleInstruction(): ObservatorySnapshot {
    this.advanceSingleInstruction();
    return this.getSnapshot();
  }

  /**
   * Advance by `dtSec` in fixed `FIXED_TICK_SEC` ticks. Whatever the caller's frame rate or
   * time warp, the tick sequence is identical so trajectories remain bit-deterministic.
   */
  public step(dtSec: number): ObservatorySnapshot {
    this.advanceTime(dtSec);
    return this.getSnapshot();
  }

  public isPaused(): boolean {
    return this.paused;
  }

  public getTimeScale(): number {
    return this.timeScale;
  }

  /** Reset deterministic tick/MCT accumulators and last keypress marker on preset load. */
  protected resetTickAccumulators(): void {
    this.tickResidualSec = 0;
    this.mctResidual = 0;
    this.lastKeypress = null;
  }

  /**
   * Advance the AGC CPU by exact matching MCTs for `dtSec` with fractional carry so CPU timers
   * remain locked to physics time across the entire flight.
   */
  protected advanceFixedAgcTick(dtSec: number): number {
    this.mctResidual += dtSec / AGC_MCT_SEC;
    const { mctsAdvanced } = this.getComputer().advanceMcts(Math.floor(this.mctResidual));
    this.mctResidual -= mctsAdvanced;
    return mctsAdvanced;
  }

  /** Press a DSKY key through hardware I/O, update keypress telemetry, observe, and log. */
  protected pressDskyKey(key: DskyKey, by: CrewKeypress["by"]): void {
    this.mctResidual -= this.getComputer().pressDskyKey(key); // Already run: the next ticks owe it
    this.keypressSeq += 1;
    this.lastKeypress = {
      seq: this.keypressSeq,
      key,
      missionTimeSec: this.getActiveVehicle().missionTimeSec,
      by,
    };
    this.observe();
    this.recordEvent("DSKY", "info", `DSKY Key: ${key}`, `Crew pressed ${key} on DSKY keypad.`);
  }

  /** Hand control authority between automated crew / PGNS and the user. */
  protected setOperationMode(mode: OperationMode): void {
    this.operationMode = mode;
    Object.assign(this.getComputer().switches.input, {
      pitchRateCmd: 0,
      rollRateCmd: 0,
      yawRateCmd: 0,
    });
    this.getComputer().switches.translation = CENTRED;
    this.onOperationModeChanged(mode);
    this.setControlMode(this.defaultControlMode(mode));
  }

  /** Whether ENGINE STOP can be let out again after it has been pressed. */
  protected engineStopReleases(): boolean {
    return false;
  }

  /** Set the active control authority mode and push updated hardware discretes. */
  /** Where the control mode switch goes when AUTO or MANUAL is chosen. */
  protected defaultControlMode(mode: OperationMode): ControlMode {
    return this.stage.defaultControlMode[mode];
  }

  protected setControlMode(mode: ControlMode): void {
    const computer = this.getComputer();
    computer.switches.controlMode = mode;
    computer.pushDiscretes(this.getActiveVehicle());
    this.recordEvent(
      "PHASE",
      "info",
      `Control Mode: ${mode}`,
      `Switched control authority to ${mode}.`
    );
  }

  private advanceSingleInstruction(): void {
    const t0 = performance.now();
    const entry = this.getComputer().stepSingleInstruction();
    this.observe();
    this.perf = {
      stepMs: performance.now() - t0,
      agcCyclesPerStep: entry.mctCost,
      fpsTarget: 60,
    };
  }

  private advanceTime(dtSec: number): void {
    const t0 = performance.now();
    if (dtSec > 0) {
      this.tickResidualSec += dtSec;
      let totalMcts = 0;
      while (this.tickResidualSec >= FIXED_TICK_SEC - 1e-12) {
        this.tickResidualSec = Math.max(0, this.tickResidualSec - FIXED_TICK_SEC);
        totalMcts += this.stepClosedLoopTick(FIXED_TICK_SEC);
      }
      this.perf = {
        stepMs: performance.now() - t0,
        agcCyclesPerStep: totalMcts,
        fpsTarget: 60,
      };
    }
    this.refreshAutoTimeScale();
  }
}
