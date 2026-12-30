/**
 * Unified Zero-Reset Continuous Apollo 11 Mission Simulation Controller
 * (KSC LC-39A T+0 -> Saturn V Ascent -> Earth Parking Orbit -> Dynamic LVDC TLI ->
 * TD&E -> 73h Translunar Coast & MCC-2 -> Far-Side LOI-1 & LOI-2 -> LM-5 Undocking &
 * Landing Gear Deploy -> DOI Burn -> Powered Descent P63/P64/P65/P68 -> Statio Tranquillitatis ->
 * Lunar Ascent & Rendezvous -> TEI -> Transearth Coast -> SM Jettison -> Atmospheric Entry -> Splashdown).
 *
 * Thin top-level `BaseStageSimulation` shell composing:
 * - `SpaceVehicle` (AS-506 physical assembly: Saturn V + Columbia + Eagle)
 * - `ApolloCrew` (scripted Apollo 11 crew across all legs)
 * - `GroundLink` (Mission Control, radio link, PAD book, digital uplinks)
 * - `MissionDirector` (5-leg timeline, burn/entry/undock watchers, high-warp coast & pacing)
 * - `ScenarioFactory` (all 27 Apollo 11 scenario initializers)
 * - `SnapshotProjector` (pure read-only `ObservatorySnapshot` projection)
 * - `FlightRecorder` & `MissionLog` (unified event & trajectory history recorders)
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  DEFAULT_PERTURBATIONS,
  type AgcRomImage,
  type ControlMode,
  type CrewKeypress,
  type CrewSwitchId,
  type DskyKey,
  type MissionEvent,
  type MissionLegId,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { ApolloCrew, SELECT_P66_KEYS, type AutomatedCrew, type PadBook } from "../crew";
import type { TrackedPhase, TrajectoryState } from "../mission-control";
import {
  CISLUNAR_CMC_REFSMMAT,
  clamp,
  type CislunarStepResult,
  type LmOrbitPhysicsEngine,
  type LmPhysicsEngine,
} from "../physics";
import type { RadioLink } from "../radio";
import type { AscentLeg } from "./ascentLeg";
import {
  BaseStageSimulation,
  type StageComputerHandle,
  type StageSpecificCommand,
} from "./baseSimulation";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import type { LuminaryLgcHarness } from "./computerHarness";
import { FlightRecorder } from "./flightRecorder";
import { GroundLink } from "./groundLink";
import { launchPlatform } from "./instrumentUnit";
import { MissionDirector, type KeyedBurnState, type MissionDirectorHost } from "./missionDirector";
import { MissionLog } from "./missionLog";
import { fromLaunchPreset, ScenarioFactory, type ScenarioHost } from "./scenarioFactory";
import { SnapshotProjector } from "./snapshotProjector";
import type { FreeBodyEciState } from "./vehicle/columbia";
import { SpaceVehicle } from "./vehicle/spaceVehicle";

/**
 * Seamless zero-reset continuous Apollo 11 mission controller spanning all 5 legs
 * (`LAUNCH` -> `CISLUNAR` -> `DESCENT` -> `ASCENT` -> `RETURN`) through one `MissionStageController` interface.
 */
export class UnifiedMissionSimulation extends BaseStageSimulation {
  // Physical AS-506 space vehicle assembly (Saturn V + Columbia + Eagle) and ground link
  private readonly ground = new GroundLink();
  private readonly vehicle: SpaceVehicle;

  // Unified scripted Apollo 11 crew across Launch, Cislunar, Descent, and Return
  private readonly crew = new ApolloCrew(
    () => this.vehicle.columbia.cislunarStep.state.missionTimeSec
  );

  // Unified event log + per-leg trajectory history recorders
  private readonly eventRecorder: FlightRecorder;
  private readonly descentLog = new MissionLog();

  // Continuous 5-leg mission timeline, high-warp coast, burn/entry watchers & pacing director
  private readonly director: MissionDirector;

  private currentPreset: SimScenarioPreset = "FULL_MISSION";
  private perturbations: PerturbationConfig;

  constructor(
    preset: SimScenarioPreset = "FULL_MISSION",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    super();
    this.perturbations = { ...DEFAULT_PERTURBATIONS, ...perturbations };
    this.vehicle = new SpaceVehicle(this.perturbations);
    this.eventRecorder = new FlightRecorder({
      idPrefix: "mission-evt",
      maxEvents: 120,
      maxHistoryPoints: 500,
      minSpacingFn: (pos) => this.director.getMinTrajectorySpacingM(pos),
    });
    this.director = new MissionDirector(this.createDirectorHost());
    this.loadPreset(preset);
  }

  public get terrainMeta(): TerrainPatchMeta {
    return this.vehicle.eagle.terrainMeta;
  }

  /** Active mission stage descriptor dynamically reflecting the current leg and coordinate frame. */
  public get stage(): MissionStageDescriptor {
    return this.director.stage;
  }

  /** Active Block II AGC ROM dynamically reflecting the active onboard computer. */
  public get rom(): AgcRomImage {
    return this.director.rom;
  }

  /** Current active mission leg (`LAUNCH`, `CISLUNAR`, `DESCENT`, `ASCENT`, or `RETURN`). */
  public getActiveLeg(): MissionLegId {
    return this.director.activeLeg;
  }

  // -------------------------------------------------------------------------
  // Test-Compatibility Delegating Accessors & Hooks
  // -------------------------------------------------------------------------

  protected get radio(): RadioLink {
    return this.ground.radio;
  }
  protected get crewPads(): PadBook {
    return this.ground.crewPads;
  }
  protected get cislunarCrew(): AutomatedCrew {
    return this.crew.cislunar;
  }
  protected get returnCrew(): AutomatedCrew {
    return this.crew.return;
  }
  protected get cislunarComputer(): CislunarComputerHarness {
    return this.vehicle.columbia.cmc;
  }
  protected get cislunarStep(): CislunarStepResult {
    return this.vehicle.columbia.cislunarStep;
  }
  protected set cislunarStep(value: CislunarStepResult) {
    this.vehicle.columbia.cislunarStep = value;
  }
  protected get csmOrbital(): FreeBodyEciState | null {
    return this.vehicle.columbia.csmOrbital;
  }
  protected get returnCsm(): FreeBodyEciState | null {
    return this.vehicle.columbia.returnCsm;
  }
  protected get returnCompanion(): FreeBodyEciState | null {
    return this.vehicle.columbia.returnCompanion;
  }
  protected get descentComputer(): LuminaryLgcHarness {
    return this.vehicle.eagle.lgc;
  }
  protected get lmPhysics(): LmPhysicsEngine {
    return this.vehicle.eagle.descentPhysics;
  }
  protected get lmVehicle(): VehicleState6Dof {
    return this.vehicle.eagle.descentVehicle;
  }
  protected get ascentLeg(): AscentLeg | null {
    return this.vehicle.eagle.ascentLeg;
  }
  protected get keyedBurn(): KeyedBurnState | null {
    return this.director.keyedBurn;
  }
  protected set keyedBurn(value: KeyedBurnState | null) {
    this.director.keyedBurn = value;
  }

  protected beginLmUndocking(): void {
    this.director.beginLmUndocking();
  }

  protected performHandoff2CislunarToDescent(orbiting: LmOrbitPhysicsEngine): void {
    this.director.performHandoff2CislunarToDescent(orbiting);
  }

  /** Let Mission Control follow the flight, and hand the crew whatever has reached them. */
  protected workGroundLoop(
    phase: TrackedPhase | null,
    state: TrajectoryState,
    burnMassKg: number,
    receiverEciM: Vec3 = state.posEciM
  ): void {
    this.mctResidual -= this.ground.trackAndDeliver({
      phase,
      state,
      burnMassKg,
      receiverEciM,
      readPlatform: () => this.vehicle.columbia.cmc.readPlatform(),
      uplinkLvdcInjection: (message) => this.vehicle.saturnV.uplinkInjection(message),
      uplinkCmcState: (message) => this.vehicle.columbia.uplinkState(message),
      onNoDescent: (reason) => this.director.giveUpDescent(reason),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  // -------------------------------------------------------------------------
  // Preset Loading, Stepping & Snapshot Projection
  // -------------------------------------------------------------------------

  /** Reset and load any Apollo 11 preset (continuous full mission or any mid-flight checkpoint). */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.currentPreset = preset;
    this.resetTickAccumulators();
    this.vehicle.resetForPreset();
    this.ground.reset();
    this.crew.flight.resetDescentPrep();
    this.vehicle.eagle.resetMissionControlState();
    // Aligned for launch, and left so unless the crew torques it. Later checkpoints start from the
    // alignment their PADs were worked out for.
    this.vehicle.columbia.resetPlatform(
      fromLaunchPreset(preset) ? launchPlatform() : CISLUNAR_CMC_REFSMMAT
    );
    this.crew.resetAll();
    this.director.resetForPreset();

    ScenarioFactory.loadPreset(preset, this.createScenarioHost());

    this.refreshAutoTimeScale();
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    return this.getSnapshot();
  }

  /**
   * Dual-mode deterministic stepping supporting exact 40 Hz (`0.025 s`) closed-loop Block II AGC
   * ticks during all active maneuvers AND fast deterministic high-warp 3-body orbital coast across
   * EPO coast, Translunar Coast, Lunar Orbit coast, and DOI -> PDI transfer coast without ever
   * overshooting any maneuver or frame handoff!
   */
  public override step(dtSec: number): ObservatorySnapshot {
    const t0 = performance.now();
    if (Number.isFinite(dtSec) && dtSec > 0) {
      const totalMcts = this.director.stepDuration(dtSec);
      this.perf = {
        stepMs: performance.now() - t0,
        agcCyclesPerStep: totalMcts,
        fpsTarget: 60,
      };
      this.vehicle.mindUndockedColumbia(this.getActiveVehicle().missionTimeSec);
    }

    this.refreshAutoTimeScale();
    return this.getSnapshot();
  }

  /** Build the complete immutable `ObservatorySnapshot` for the active leg. */
  public getSnapshot(): ObservatorySnapshot {
    return SnapshotProjector.project({
      currentPreset: this.currentPreset,
      activeLeg: this.director.activeLeg,
      stage: this.stage,
      vehicle: this.vehicle,
      crew: this.crew,
      crewPads: this.ground.crewPads,
      eventRecorder: this.eventRecorder,
      descentLog: this.descentLog,
      received: this.ground.received.view,
      operationMode: this.operationMode,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      perturbations: this.perturbations,
      lastKeypress: this.lastKeypress,
      perf: this.perf,
      cislunarMode: this.director.cislunarMode,
      returnMode: this.director.returnMode,
      mcc2DeltaVMps: this.director.mcc2DeltaVMps,
      doiWindowSec: this.director.doiWindowSec,
      returnMccDeltaVMps: this.director.returnMccDeltaVMps,
      orbitComputer: this.director.orbitComputer,
      getEffectiveCislunarPhase: () => this.director.getEffectiveCislunarPhase(),
      getCislunarLvdcAuthority: () => this.director.getCislunarLvdcAuthority(),
      getEffectiveReturnPhase: () => this.director.getEffectiveReturnPhase(),
      estimateReturnNextEventEtaSec: () => this.director.estimateReturnNextEventEtaSec(),
    });
  }

  // -------------------------------------------------------------------------
  // BaseStageSimulation Hooks
  // -------------------------------------------------------------------------

  protected getComputer(): StageComputerHandle {
    return this.director.getActiveComputer();
  }

  protected getActiveVehicle(): VehicleState6Dof {
    return this.director.getActiveVehicle();
  }

  protected getCurrentPreset(): SimScenarioPreset {
    return this.currentPreset;
  }

  protected setPerturbations(patch: Partial<PerturbationConfig>): void {
    this.perturbations = { ...this.perturbations, ...patch };
    this.vehicle.setPerturbations(this.perturbations);
    if (this.director.activeLeg === "CISLUNAR" && !this.vehicle.eagle.orbitPhysics) {
      this.vehicle.columbia.refreshCislunarPrediction(true);
    }
  }

  protected recordEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    const t = this.getActiveVehicle().missionTimeSec;
    this.eventRecorder.addEvent(t, kind, severity, title, detail);
  }

  protected override defaultControlMode(mode: OperationMode): ControlMode {
    // In lunar orbit Eagle's computer has no attitude hold to fly on, so the stick works the jets
    if (this.vehicle.eagle.orbitPhysics && mode === "MANUAL") return "MANUAL_DIRECT";
    return super.defaultControlMode(mode);
  }

  protected override onOperationModeChanged(mode: OperationMode): void {
    this.director.onOperationModeChanged(mode);
  }

  protected override pressDskyKey(key: DskyKey, by: CrewKeypress["by"]): void {
    super.pressDskyKey(key, by);
    this.ground.received.keyPressed(key);
  }

  protected override engineStopReleases(): boolean {
    return this.director.activeLeg === "DESCENT" || this.director.activeLeg === "ASCENT";
  }

  protected override handleStageCommand(cmd: StageSpecificCommand, by: CrewKeypress["by"]): void {
    if (cmd.type === "SEPARATE_SM") return this.director.throwSeparationSwitch(by);
    if (this.director.activeLeg !== "DESCENT") return;

    switch (cmd.type) {
      case "INJECT_RR_OVERLOAD":
        this.vehicle.eagle.injectRrOverload();
        this.refreshAutoTimeScale();
        return;

      case "REDESIGNATE_LPD":
        this.vehicle.eagle.redesignateLpd(
          cmd.downrangeClicks,
          cmd.crossrangeClicks,
          (kind, severity, title, detail) => this.recordEvent(kind, severity, title, detail)
        );
        return;

      case "ROD_CLICK":
        this.vehicle.eagle.clickRod(cmd.deltaClicks, (kind, severity, title, detail) =>
          this.recordEvent(kind, severity, title, detail)
        );
        return;

      case "ENGAGE_P66":
        this.setControlMode("P66_ROD");
        for (const key of SELECT_P66_KEYS) {
          this.pressDskyKey(key, by);
        }
        return;
    }
  }

  protected override operateSwitch(id: CrewSwitchId): void {
    if (this.director.activeLeg === "ASCENT") return this.vehicle.eagle.operateSwitch(id);
    if (this.director.activeLeg !== "CISLUNAR" || this.vehicle.eagle.orbitPhysics) return;
    this.vehicle.columbia.throwSwitch(id);
  }

  protected stepClosedLoopTick(dtSec: number): number {
    return this.director.stepClosedLoopTick(dtSec);
  }

  protected observe(): void {
    this.director.observe();
  }

  protected refreshAutoTimeScale(): void {
    if (!this.autoTimeScale) return;
    this.director.paceForLeg();
    if (this.operationMode === "MANUAL") {
      const { missionTimeSec } = this.getActiveVehicle();
      this.timeScale = Math.min(this.timeScale, this.ground.received.warpLimit(missionTimeSec));
    }
  }

  // -------------------------------------------------------------------------
  // Host Adapters
  // -------------------------------------------------------------------------

  private createDirectorHost(): MissionDirectorHost {
    return {
      vehicle: this.vehicle,
      ground: this.ground,
      crew: this.crew,
      eventRecorder: this.eventRecorder,
      descentLog: this.descentLog,
      getOperationMode: () => this.operationMode,
      getAutoTimeScale: () => this.autoTimeScale,
      getLastKeypress: () => this.lastKeypress,
      getTimeScale: () => this.timeScale,
      setTimeScale: (value) => {
        this.timeScale = value;
      },
      getTickResidualSec: () => this.tickResidualSec,
      setTickResidualSec: (value) => {
        this.tickResidualSec = value;
      },
      advanceFixedAgcTick: (dtSec) => this.advanceFixedAgcTick(dtSec),
      executeCommand: (cmd, by) => this.executeCommand(cmd, by),
      defaultControlMode: (mode) => this.defaultControlMode(mode),
      setControlMode: (mode) => this.setControlMode(mode),
      refreshAutoTimeScale: () => this.refreshAutoTimeScale(),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      workGroundLoop: (phase, state, burnMassKg, receiverEciM) =>
        this.workGroundLoop(phase, state, burnMassKg, receiverEciM),
      beginLmUndocking: () => this.beginLmUndocking(),
      performHandoff2CislunarToDescent: (orbiting) =>
        this.performHandoff2CislunarToDescent(orbiting),
    };
  }

  private createScenarioHost(): ScenarioHost {
    return {
      currentPreset: this.currentPreset,
      operationMode: this.operationMode,
      timeScale: this.timeScale,
      perturbations: this.perturbations,
      vehicle: this.vehicle,
      ground: this.ground,
      crew: this.crew,
      eventRecorder: this.eventRecorder,
      descentLog: this.descentLog,
      setSimulationState: (patch) => this.director.applyScenarioState(patch),
      resetReturnStateFields: () => this.director.resetReturnStateFields(),
      deductMctResidual: (mcts) => {
        this.mctResidual -= mcts;
      },
      beginAscentLeg: (start) => this.director.beginAscentLeg(start),
      beginLmUndocking: () => this.beginLmUndocking(),
      workNextCoastBurn: () => this.director.workNextCoastBurn(),
      startDocking: () => this.director.startDocking(),
      estimateReturnNextEventEtaSec: () => this.director.estimateReturnNextEventEtaSec(),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    };
  }
}
