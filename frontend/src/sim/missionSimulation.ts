/**
 * Closed-loop Apollo 11 powered descent.
 *
 * Extends `BaseStageSimulation` for deterministic 40 Hz stepping, fractional MCT
 * advancement, and common command dispatch; owns only Lunar Powered Descent specifics:
 * - `LuminaryLgcHarness` (Block II AGC + `LUMINARY-099-PERILUNE`)
 * - `LmPhysicsEngine` (6-DOF lunar descent vehicle)
 * - `RendezvousRadarInterference` (1202/1201 cycle stealing)
 * - `AutomatedCrew` (scripted DSKY procedures & alarm recovery)
 * - `MissionLog` (descent phase/radar/propellant/touchdown observer)
 *
 * Pure TypeScript: runs identically in the Web Worker and in Vitest.
 */

import type { AgcCpu } from "../agc";
import {
  DEFAULT_PERTURBATIONS,
  POWERED_DESCENT_STAGE,
  type AgcRomImage,
  type CrewKeypress,
  type MissionEvent,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type VehicleState6Dof,
} from "../contracts";
import { AutomatedCrew, dapEquivalentStick, getActiveCrewCallout, SELECT_P66_KEYS } from "../crew";
import { getTerrainMeta, LmPhysicsEngine } from "../physics";
import { predictTrajectory, withTargetRanges } from "./agcDownlink";
import {
  BaseStageSimulation,
  FIXED_TICK_SEC,
  type StageComputerHandle,
  type StageSpecificCommand,
} from "./baseSimulation";
import { LuminaryLgcHarness } from "./computerHarness";
import { MissionLog } from "./missionLog";
import { RendezvousRadarInterference } from "./rendezvousRadar";
import { computeAutoTimeScale } from "./timeWarp";

export { FIXED_TICK_SEC };

export class MissionSimulation extends BaseStageSimulation {
  public readonly stage: MissionStageDescriptor = POWERED_DESCENT_STAGE;
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly physics: LmPhysicsEngine;
  public readonly terrainMeta: TerrainPatchMeta;

  private readonly computer: LuminaryLgcHarness;
  private readonly rendezvousRadar = new RendezvousRadarInterference();
  private readonly crew = new AutomatedCrew();
  private readonly log = new MissionLog();

  private preset: SimScenarioPreset = "PDI_FULL";
  private latestVehicle!: VehicleState6Dof;

  constructor(
    preset: SimScenarioPreset = "PDI_FULL",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    super();
    this.computer = new LuminaryLgcHarness();
    this.rom = this.computer.rom;
    this.cpu = this.computer.cpu;
    this.physics = new LmPhysicsEngine(preset, { ...DEFAULT_PERTURBATIONS, ...perturbations });
    this.terrainMeta = getTerrainMeta();
    this.loadPreset(preset);
  }

  /** Reset vehicle, computer and records to a scenario. Who is at the controls does not change. */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.preset = preset;
    this.computer.resetSwitches(this.stage.defaultControlMode[this.operationMode]);
    this.resetTickAccumulators();

    const vehicle = this.physics.loadPreset(preset);
    this.latestVehicle = vehicle;
    this.rendezvousRadar.reset(vehicle.missionTimeSec);
    this.crew.takeOver(vehicle.missionTimeSec);

    const { progId, phase } = this.computer.loadCheckpoint(preset, vehicle, [0, 0, 0]);
    this.log.reset(vehicle, phase);
    this.log.add(
      "PHASE",
      "info",
      `Preset Loaded: ${preset}`,
      `AGC ${this.rom.name} initialized in P${progId} at alt ${Math.round(vehicle.altitudeM)} m.`
    );

    this.refreshAutoTimeScale();
    return this.getSnapshot();
  }

  /** The AGC's own navigation estimate, for comparison with physics truth. */
  public getAgcNavStateDebug(): ReturnType<LuminaryLgcHarness["readNavigation"]> {
    return this.computer.readNavigation();
  }

  /** Build the complete immutable `ObservatorySnapshot` for UI and renderer. */
  public getSnapshot(): ObservatorySnapshot {
    const { phase } = this.computer.readProgramState();
    const klumpp = this.readGuidance();
    const vehicle = withTargetRanges(this.latestVehicle, klumpp.lpdTargetEnuM);
    const dap = this.computer.readDap();
    const { controlMode, input } = this.computer.switches;

    return {
      stage: this.stage,
      companionBodies: [],
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode,
      perturbations: this.physics.getPerturbations(),
      vehicle,
      klumpp,
      dap,
      agc: this.computer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO"
            ? dapEquivalentStick(dap)
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.log.getEvents(),
      activeCrewCallout: getActiveCrewCallout(vehicle.missionTimeSec),
      trajectoryHistoryEnuM: this.log.getTrajectory(),
      predictedTrajectoryEnuM: predictTrajectory(vehicle, klumpp),
      perf: { ...this.perf },
    };
  }

  protected getComputer(): StageComputerHandle {
    return this.computer;
  }

  protected getActiveVehicle(): VehicleState6Dof {
    return this.latestVehicle;
  }

  protected getCurrentPreset(): SimScenarioPreset {
    return this.preset;
  }

  protected setPerturbations(perturbations: Partial<PerturbationConfig>): void {
    this.physics.setPerturbations(perturbations);
  }

  protected recordEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    this.log.add(kind, severity, title, detail);
  }

  protected override onOperationModeChanged(mode: OperationMode): void {
    if (mode === "AUTO") {
      this.crew.takeOver(this.latestVehicle.missionTimeSec);
    }
  }

  protected override handleStageCommand(cmd: StageSpecificCommand, by: CrewKeypress["by"]): void {
    switch (cmd.type) {
      case "INJECT_RR_OVERLOAD":
        this.rendezvousRadar.startTestBurst();
        this.refreshAutoTimeScale();
        return;

      case "REDESIGNATE_LPD": {
        this.computer.clickLpd(cmd.downrangeClicks, cmd.crossrangeClicks);
        const [east, north] = this.readGuidance().redesignationOffsetEnuM;
        this.log.add(
          "PHASE",
          "info",
          "LPD Redesignation",
          `Landing target shifted to E ${east} m, N ${north} m via HANDRUPT.`
        );
        return;
      }

      case "ROD_CLICK": {
        this.computer.clickRod(cmd.deltaClicks);
        this.log.add(
          "PHASE",
          "info",
          "P66 ROD Click",
          `Vertical descent rate target set to ${this.computer.readNavigation().rodCmdMps.toFixed(2)} m/s via HANDRUPT.`
        );
        return;
      }

      case "ENGAGE_P66":
        this.setControlMode("P66_ROD");
        for (const key of SELECT_P66_KEYS) {
          this.pressDskyKey(key, by);
        }
        return;
    }
  }

  protected stepClosedLoopTick(dtSec: number): number {
    // 1. The crew looks at the panel and acts
    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: this.latestVehicle.missionTimeSec,
        progLampLit: this.computer.isProgLampLit(),
        onSurface: this.latestVehicle.touchdownStatus.startsWith("LANDED"),
      };
      for (const action of this.crew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    // 2. The Rendezvous Radar steals memory cycles
    this.computer.injectCycleSteal(
      this.rendezvousRadar.step(
        this.latestVehicle.missionTimeSec,
        dtSec,
        this.physics.getPerturbations().rrSlewAlarm1202
      )
    );

    // 3. AGC outputs drive the vehicle, and its sensors drive the AGC inputs
    const result = this.physics.step(dtSec, this.computer.readActuators());
    this.latestVehicle = result.state;
    this.computer.pushSensors(result.state, result.pipaDeltaPulses);

    // 4. The AGC runs for the same interval with fractional MCT carry
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);

    this.observe();
    this.computer.recordTelemetry(mctsAdvanced);
    this.log.recordPosition(result.state);
    return mctsAdvanced;
  }

  /** Mirror the alarm onto the DSKY telemetry latch and log anything that changed. */
  protected observe(): void {
    const program = this.computer.syncDisplayAlarms();
    this.log.observe(program, this.latestVehicle);
  }

  protected refreshAutoTimeScale(): void {
    if (!this.autoTimeScale) return;
    const { phase, alarmCode } = this.computer.readProgramState();
    this.timeScale = computeAutoTimeScale(
      this.latestVehicle,
      phase,
      alarmCode,
      this.rendezvousRadar.isActive()
    );
  }

  private readGuidance() {
    const { boulderFieldAtLanding } = this.physics.getPerturbations();
    return this.computer.readGuidance(this.latestVehicle, boulderFieldAtLanding);
  }
}
