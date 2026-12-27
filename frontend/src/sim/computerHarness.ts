/**
 * Flight Computer Harness abstraction decoupling simulation orchestration from a
 * specific onboard computer ROM / erasable memory map.
 *
 * Today `LuminaryLgcHarness` binds the Block II `AgcCpu` + `LUMINARY-099-PERILUNE` ROM
 * for Powered Descent (and future Lunar Ascent / Rendezvous). Future stages plug in
 * `ColossusCmcHarness` (CSM LOI/TEI/Reentry) or `LvdcHarness` (Saturn V Launch/TLI)
 * through this same contract without changing the closed-loop simulation director.
 */

import { AgcCpu } from "../agc";
import type {
  AgcRomImage,
  AgcSnapshot,
  DapPhasePlaneState,
  DskyKey,
  FlightComputerId,
  GuidancePhase,
  KlumppState,
  SimScenarioPreset,
  Vec3,
  VehicleState6Dof,
} from "../contracts";
import { buildLuminaryRom } from "../fsw";
import type { LmActuatorCommand } from "../physics";
import {
  DapRecorder,
  ExecutiveMonitor,
  readGuidance,
  readNavigation,
  readProgramState,
  readWaitlist,
} from "./agcDownlink";
import { AgcVehicleInterface, NEUTRAL_INPUT, type CockpitSwitches } from "./agcInterface";
import { uplinkInitialState } from "./agcUplink";

export interface ComputerProgramState {
  readonly progId: number;
  readonly phase: GuidancePhase;
  readonly alarmCode: number | null;
  readonly restartCount: number;
}

/** Narrow hardware-boundary harness between a simulation stage and its onboard computer. */
export interface FlightComputerHarness<TVehicle, TActuator, TGuidance> {
  readonly computerId: FlightComputerId;
  readonly rom: AgcRomImage;
  resetWithUplink(
    preset: SimScenarioPreset,
    vehicle: TVehicle,
    initialDeltaPulses: Vec3
  ): ComputerProgramState;
  readActuators(): TActuator;
  pushSensors(vehicle: TVehicle, deltaPulses: Vec3): void;
  pushDiscretes(vehicle: TVehicle): void;
  injectCycleSteal(mcts: number): void;
  advanceMcts(mcts: number): { mctsAdvanced: number };
  stepSingleInstruction(): { mctCost: number };
  pressDskyKey(key: DskyKey): void;
  isProgLampLit(): boolean;
  syncDisplayAlarms(): ComputerProgramState;
  recordTelemetry(mctsAdvanced: number): void;
  readProgramState(): ComputerProgramState;
  readGuidance(vehicle: TVehicle, boulderFieldAtLanding: boolean): TGuidance;
  readDap(): DapPhasePlaneState;
  readSnapshot(): AgcSnapshot;
}

/** Block II Lunar Module Guidance Computer (LGC) running clean-room `LUMINARY-099-PERILUNE`. */
export class LuminaryLgcHarness implements FlightComputerHarness<
  VehicleState6Dof,
  LmActuatorCommand,
  KlumppState
> {
  public readonly computerId: FlightComputerId = "LGC_LUMINARY";
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly io: AgcVehicleInterface;

  private readonly dap = new DapRecorder();
  private readonly executive = new ExecutiveMonitor();
  private latchedRestartCount = 0;

  constructor() {
    this.rom = buildLuminaryRom();
    this.cpu = new AgcCpu({ traceCapacity: 128, channelWriteCapacity: 64 });
    this.io = new AgcVehicleInterface(this.cpu);
  }

  public get switches(): CockpitSwitches {
    return this.io.switches;
  }

  public set switches(next: CockpitSwitches) {
    this.io.switches = next;
  }

  public resetSwitches(controlMode: CockpitSwitches["controlMode"]): void {
    this.io.switches = {
      controlMode,
      input: { ...NEUTRAL_INPUT },
    };
  }

  public resetWithUplink(
    preset: SimScenarioPreset,
    vehicle: VehicleState6Dof,
    initialDeltaPulses: Vec3 = [0, 0, 0]
  ): ComputerProgramState {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);
    uplinkInitialState(this.cpu, preset, vehicle);
    this.io.pushSensors(vehicle, initialDeltaPulses);
    this.cpu.advanceMcts(250); // GOJAM
    this.dap.reset();
    this.executive.reset(this.cpu);
    return readProgramState(this.cpu);
  }

  public readActuators(): LmActuatorCommand {
    return this.io.readActuators();
  }

  public pushSensors(vehicle: VehicleState6Dof, pipaDeltaPulses: Vec3): void {
    this.io.pushSensors(vehicle, pipaDeltaPulses);
  }

  public pushDiscretes(vehicle: VehicleState6Dof): void {
    this.io.pushDiscretes(vehicle);
  }

  public injectCycleSteal(mcts: number): void {
    this.cpu.injectCycleSteal(mcts);
  }

  public advanceMcts(mcts: number): { mctsAdvanced: number } {
    return this.cpu.advanceMcts(mcts);
  }

  public stepSingleInstruction(): { mctCost: number } {
    return this.cpu.stepInstruction();
  }

  public pressDskyKey(key: DskyKey): void {
    this.io.pressDskyKey(key);
  }

  public clickLpd(downrangeClicks: number, crossrangeClicks: number): void {
    this.io.clickLpd(downrangeClicks, crossrangeClicks);
  }

  public clickRod(deltaClicks: number): void {
    this.io.clickRod(deltaClicks);
  }

  public isProgLampLit(): boolean {
    return this.cpu.dsky.getState().lamps.prog;
  }

  /** Mirror active AGC alarm state onto the DSKY telemetry latch. */
  public syncDisplayAlarms(): ComputerProgramState {
    const program = readProgramState(this.cpu);
    const shown = this.cpu.dsky.getState();
    if (program.alarmCode !== null) {
      if (shown.alarmCode === null || program.restartCount > this.latchedRestartCount) {
        this.cpu.dsky.latchAlarm(program.alarmCode);
      }
    } else if (shown.alarmCode !== null) {
      this.cpu.dsky.clearAlarm();
      this.cpu.dsky.setRestartLamp(false);
    }
    this.latchedRestartCount = program.restartCount;
    return program;
  }

  public recordTelemetry(mctsAdvanced: number): void {
    this.dap.record(this.cpu);
    this.executive.record(this.cpu, mctsAdvanced);
  }

  public readProgramState(): ComputerProgramState {
    return readProgramState(this.cpu);
  }

  public readNavigation(): ReturnType<typeof readNavigation> {
    return readNavigation(this.cpu);
  }

  public readGuidance(vehicle: VehicleState6Dof, boulderFieldAtLanding: boolean): KlumppState {
    return readGuidance(this.cpu, vehicle, boulderFieldAtLanding);
  }

  public readDap(): DapPhasePlaneState {
    return this.dap.read(this.cpu);
  }

  public readSnapshot(): AgcSnapshot {
    const { alarmCode, restartCount } = readProgramState(this.cpu);
    return this.cpu.snapshot({
      waitlist: readWaitlist(this.cpu, this.rom),
      ...this.executive.read(this.cpu),
      restartCount,
      lastAlarmCode: alarmCode,
      erasableSampleCount: 256,
    });
  }
}
