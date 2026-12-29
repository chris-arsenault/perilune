/**
 * Flight Computer Harness abstraction decoupling simulation orchestration from a
 * specific onboard computer ROM / erasable memory map.
 *
 * `BaseAgcHarness` factors out all shared Block II AGC lifecycle, DSKY alarm latch,
 * telemetry recording, and snapshot assembly wrappers, while stage-specific harnesses
 * (`LuminaryLgcHarness`, `LaunchComputerHarness`, and future stages) implement only
 * their stage's uplink, sensor/actuator wiring, guidance downlink, and waitlist specs.
 */

import { AgcCpu } from "../agc";
import {
  AgcChannelIds,
  type AgcRomImage,
  type AgcSnapshot,
  type AgcWaitlistEntry,
  type CislunarTelemetry,
  type DapPhasePlaneState,
  type DskyKey,
  type DskyState,
  type FlightComputerId,
  type GuidancePhase,
  type KlumppState,
  type Mat3,
  type SimScenarioPreset,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { ASCENT_ERASABLE, buildLuminaryRom, ENGINE_ON_BIT } from "../fsw";
import type { LmActuatorCommand } from "../physics";
import {
  AscentDapRecorder,
  DapRecorder,
  ExecutiveMonitor,
  readDescentPreparation,
  readGuidance,
  readNavigation,
  readOrbitBurn,
  readOrbitGuidance,
  readPendingBurn,
  readProgramState,
  readRendezvous,
  readWaitlist,
  type PendingBurn,
} from "./agcDownlink";
import type { AgcDapRecorder, AgcExecutiveMonitor } from "./agcDownlinkBase";
import { AgcVehicleInterface, type AscentStageInputs } from "./agcInterface";
import type { BaseAgcHardwareInterface, CockpitSwitches } from "./agcInterfaceBase";
import {
  writeAscentCheckpointMemory,
  writeCheckpointMemory,
  type AscentCheckpointMemory,
} from "./agcCheckpoint";

export interface ComputerProgramState {
  readonly progId: number;
  readonly phase: GuidancePhase;
  readonly alarmCode: number | null;
  readonly restartCount: number;
}

/** Narrow hardware-boundary harness between a simulation stage and its onboard computer. */
export interface FlightComputerHarness<
  TVehicle,
  TActuator,
  TGuidance,
  TSensorCtx = void,
  TGuidanceCtx = void,
> {
  readonly computerId: FlightComputerId;
  readonly rom: AgcRomImage;
  readActuators(): TActuator;
  pushSensors(
    vehicle: TVehicle,
    deltaPulses: Vec3,
    ...ctx: TSensorCtx extends void ? [] : [sensorCtx: TSensorCtx]
  ): void;
  pushDiscretes(vehicle: TVehicle): void;
  injectCycleSteal(mcts: number): void;
  advanceMcts(mcts: number): { mctsAdvanced: number };
  stepSingleInstruction(): { mctCost: number };
  pressDskyKey(key: DskyKey): number;
  isProgLampLit(): boolean;
  readDsky(): DskyState;
  syncDisplayAlarms(): ComputerProgramState;
  recordTelemetry(mctsAdvanced: number): void;
  readProgramState(): ComputerProgramState;
  readGuidance(
    vehicle: TVehicle,
    ...ctx: TGuidanceCtx extends void ? [] : [guidanceCtx: TGuidanceCtx]
  ): TGuidance;
  readDap(): DapPhasePlaneState;
  readWaitlist(): AgcWaitlistEntry[];
  readSnapshot(): AgcSnapshot;
}

/**
 * Shared abstract base harness for Block II AGC flight computers (LGC Luminary & CMC Colossus).
 */
export abstract class BaseAgcHarness<
  TVehicle,
  TActuator,
  TGuidance,
  TInterface extends BaseAgcHardwareInterface,
  TSensorCtx = void,
  TGuidanceCtx = void,
> implements FlightComputerHarness<TVehicle, TActuator, TGuidance, TSensorCtx, TGuidanceCtx> {
  public abstract readonly computerId: FlightComputerId;
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly io: TInterface;

  protected readonly dap: AgcDapRecorder;
  protected readonly executive: AgcExecutiveMonitor;
  protected latchedRestartCount = 0;

  constructor(
    rom: AgcRomImage,
    createIo: (cpu: AgcCpu) => TInterface,
    dap: AgcDapRecorder,
    executive: AgcExecutiveMonitor,
    cpu = new AgcCpu({ traceCapacity: 128, channelWriteCapacity: 64 })
  ) {
    this.rom = rom;
    this.cpu = cpu;
    this.io = createIo(this.cpu);
    this.dap = dap;
    this.executive = executive;
  }

  public get switches(): CockpitSwitches {
    return this.io.switches;
  }

  public set switches(next: CockpitSwitches) {
    this.io.switches = next;
  }

  public resetSwitches(controlMode: CockpitSwitches["controlMode"]): void {
    this.io.resetSwitches(controlMode);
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

  public pressDskyKey(key: DskyKey): number {
    return this.io.pressDskyKey(key);
  }

  /** What the DSKY shows. */
  public readDsky(): DskyState {
    return this.cpu.dsky.getState();
  }

  public isProgLampLit(): boolean {
    return this.cpu.dsky.getState().lamps.prog;
  }

  /** Mirror active AGC alarm state onto the DSKY telemetry latch. */
  public syncDisplayAlarms(): ComputerProgramState {
    const program = this.readProgramState();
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

  public readDap(): DapPhasePlaneState {
    return this.dap.read(this.cpu);
  }

  public readSnapshot(): AgcSnapshot {
    const { alarmCode, restartCount } = this.readProgramState();
    return this.cpu.snapshot({
      waitlist: this.readWaitlist(),
      ...this.executive.read(this.cpu),
      restartCount,
      lastAlarmCode: alarmCode,
      erasableSampleCount: 256,
    });
  }

  protected resetTelemetryMonitors(): void {
    this.dap.reset();
    this.executive.reset(this.cpu);
  }

  public abstract readActuators(): TActuator;
  public abstract pushSensors(
    vehicle: TVehicle,
    deltaPulses: Vec3,
    ...ctx: TSensorCtx extends void ? [] : [sensorCtx: TSensorCtx]
  ): void;
  public abstract pushDiscretes(vehicle: TVehicle): void;
  public abstract readProgramState(): ComputerProgramState;
  public abstract readGuidance(
    vehicle: TVehicle,
    ...ctx: TGuidanceCtx extends void ? [] : [guidanceCtx: TGuidanceCtx]
  ): TGuidance;
  public abstract readWaitlist(): AgcWaitlistEntry[];
}

/** Block II Lunar Module Guidance Computer (LGC) running clean-room `LUMINARY-099-PERILUNE`. */
export class LuminaryLgcHarness extends BaseAgcHarness<
  VehicleState6Dof,
  LmActuatorCommand,
  KlumppState,
  AgcVehicleInterface,
  void,
  boolean
> {
  public readonly computerId: FlightComputerId = "LGC_LUMINARY";
  private readonly ascentDap = new AscentDapRecorder();

  constructor() {
    super(
      buildLuminaryRom(),
      (cpu) => new AgcVehicleInterface(cpu),
      new DapRecorder(),
      new ExecutiveMonitor()
    );
  }

  /**
   * Start the computer part-way through descent for a jump-in preset, by writing its
   * memory. Nothing else does that: from orbit it learns its state by uplink and keyboard.
   */
  public loadCheckpoint(
    preset: SimScenarioPreset,
    vehicle: VehicleState6Dof,
    initialDeltaPulses: Vec3 = [0, 0, 0]
  ): ComputerProgramState {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);
    this.cpu.runClockOnly(vehicle.missionTimeSec);
    writeCheckpointMemory(this.cpu, preset, vehicle);
    this.io.pushSensors(vehicle, initialDeltaPulses);
    this.cpu.advanceMcts(250); // GOJAM
    this.resetTelemetryMonitors();
    return this.readProgramState();
  }

  /** The same for a preset that starts on the Moon or in the rendezvous. */
  public loadAscentCheckpoint(memory: AscentCheckpointMemory): void {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);
    this.cpu.runClockOnly(memory.missionTimeSec);
    writeAscentCheckpointMemory(this.cpu, memory);
    this.resetTelemetryMonitors();
  }

  /**
   * Switch on in lunar orbit, idling in P00. It is given the time and nothing else: position,
   * velocity and burn data are not aboard until someone enters them.
   */
  public powerUpInOrbit(vehicle: VehicleState6Dof): void {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);
    this.cpu.runClockOnly(vehicle.missionTimeSec);
    this.io.pushSensors(vehicle, [0, 0, 0]);
    this.cpu.advanceMcts(2_000);
    this.resetTelemetryMonitors();
  }

  /** Keep the mission clock counting through a coast too long to run instructions for. */
  public runClockOnly(seconds: number): void {
    this.cpu.runClockOnly(seconds);
  }

  /** One word of the digital uplink. */
  public receiveUplinkWord(word: number): void {
    this.io.receiveUplinkWord(word);
  }

  public readDescentPreparation(): ReturnType<typeof readDescentPreparation> {
    return readDescentPreparation(this.cpu);
  }

  public readPendingBurn(): PendingBurn | null {
    return readPendingBurn(this.cpu);
  }

  public readOrbitBurn(): ReturnType<typeof readOrbitBurn> {
    return readOrbitBurn(this.cpu);
  }

  public readOrbitGuidance(
    vehicle: VehicleState6Dof,
    moon: Pick<CislunarTelemetry, "moonPositionEciM" | "moonVelocityEciMps">,
    platform: Mat3
  ): KlumppState {
    const { moonPositionEciM, moonVelocityEciMps } = moon;
    return readOrbitGuidance(this.cpu, vehicle, moonPositionEciM, moonVelocityEciMps, platform);
  }

  public readActuators(): LmActuatorCommand {
    return this.io.readActuators();
  }

  public pushSensors(vehicle: VehicleState6Dof, pipaDeltaPulses: Vec3): void {
    this.io.pushSensors(vehicle, pipaDeltaPulses);
  }

  /** The ascent stage's autopilot has taken over from the one of the descent. */
  private get ascentAutopilot(): boolean {
    return this.cpu.memory.erasable[ASCENT_ERASABLE.DAPON] !== 0;
  }

  protected override resetTelemetryMonitors(): void {
    super.resetTelemetryMonitors();
    this.ascentDap.reset();
    this.io.zeroRadarCdus();
  }

  public override recordTelemetry(mctsAdvanced: number): void {
    super.recordTelemetry(mctsAdvanced);
    if (this.ascentAutopilot) this.ascentDap.record(this.cpu);
  }

  public override readDap(): DapPhasePlaneState {
    return this.ascentAutopilot ? this.ascentDap.read(this.cpu) : super.readDap();
  }

  public readRendezvous(): ReturnType<typeof readRendezvous> {
    return readRendezvous(this.cpu);
  }

  public pushAscentStage(inputs: AscentStageInputs): void {
    this.io.pushAscentStage(inputs);
  }

  public readAscentStageOutputs(): ReturnType<AgcVehicleInterface["readAscentStageOutputs"]> {
    return this.io.readAscentStageOutputs();
  }

  /** Run until the engine or a jet is switched, for `maxMcts` at most. Returns the time taken. */
  public advanceUntilSwitching(maxMcts: number): number {
    const outputs = (): number =>
      this.cpu.getChannel(AgcChannelIds.CHAN_PYJETS) |
      (this.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS) << 8) |
      ((this.cpu.getChannel(AgcChannelIds.CHAN_DSALMOUT) & ENGINE_ON_BIT) << 8);
    const before = outputs();
    return this.cpu.advanceMcts(maxMcts, () => outputs() !== before).mctsAdvanced;
  }

  public pushDiscretes(vehicle: VehicleState6Dof): void {
    this.io.pushDiscretes(vehicle);
  }

  public clickLpd(downrangeClicks: number, crossrangeClicks: number): void {
    this.io.clickLpd(downrangeClicks, crossrangeClicks);
  }

  public clickRod(deltaClicks: number): void {
    this.io.clickRod(deltaClicks);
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

  public readWaitlist(): AgcWaitlistEntry[] {
    return readWaitlist(this.cpu, this.rom);
  }
}
