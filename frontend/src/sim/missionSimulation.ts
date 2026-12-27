/**
 * Closed-loop Apollo 11 powered descent.
 *
 * Owns the clock and the order of events in a tick; the parts live elsewhere:
 * - `agcInterface` wires the AGC to the vehicle (the only path between them)
 * - `rendezvousRadar` steals memory cycles
 * - `crew/` presses keys in AUTO, through the same commands a person uses
 * - `agcUplink`, `agcDownlink`, `missionLog` and `timeWarp` load, observe and pace the flight
 *
 * Pure TypeScript: runs identically in the Web Worker and in Vitest.
 */

import { AgcCpu } from "../agc";
import {
  AGC_MCT_SEC,
  DEFAULT_PERTURBATIONS,
  type AgcRomImage,
  type ControlMode,
  type CrewKeypress,
  type DskyKey,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type SimCommand,
  type SimPerfStats,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type VehicleState6Dof,
} from "../contracts";
import { AutomatedCrew, dapEquivalentStick, getActiveCrewCallout, SELECT_P66_KEYS } from "../crew";
import { buildLuminaryRom } from "../fsw";
import { clamp, getTerrainMeta, LmPhysicsEngine } from "../physics";
import {
  DapRecorder,
  ExecutiveMonitor,
  predictTrajectory,
  readGuidance,
  readNavigation,
  readProgramState,
  readWaitlist,
  withTargetRanges,
} from "./agcDownlink";
import { AgcVehicleInterface, NEUTRAL_INPUT } from "./agcInterface";
import { uplinkInitialState } from "./agcUplink";
import { MissionLog } from "./missionLog";
import { RendezvousRadarInterference } from "./rendezvousRadar";
import { computeAutoTimeScale } from "./timeWarp";

export const FIXED_TICK_SEC = 0.025; // 40 Hz deterministic closed-loop tick (1/4 of 100 ms T5RUPT, 1x of 25 ms TIME6)

/** Control mode each operator starts from. */
const CONTROL_MODE_FOR: Record<OperationMode, ControlMode> = {
  AUTO: "PGNS_AUTO",
  MANUAL: "P66_ROD",
};

export class MissionSimulation {
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly physics: LmPhysicsEngine;
  public readonly terrainMeta: TerrainPatchMeta;

  private readonly agcInterface: AgcVehicleInterface;
  private readonly rendezvousRadar = new RendezvousRadarInterference();
  private readonly crew = new AutomatedCrew();
  private readonly log = new MissionLog();
  private readonly dap = new DapRecorder();
  private readonly executive = new ExecutiveMonitor();

  private preset: SimScenarioPreset = "PDI_FULL";
  private operationMode: OperationMode = "AUTO";
  private paused = false;
  private timeScale = 1;
  private autoTimeScale = true;
  private latestVehicle!: VehicleState6Dof;
  private lastKeypress: CrewKeypress | null = null;
  private keypressSeq = 0;
  private latchedRestartCount = 0;

  // Exact fixed-timestep and fractional MCT accumulators to keep CPU & physics deterministic
  private tickResidualSec = 0;
  private mctResidual = 0;

  private perf: SimPerfStats = { stepMs: 0, agcCyclesPerStep: 0, fpsTarget: 60 };

  constructor(
    preset: SimScenarioPreset = "PDI_FULL",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    this.rom = buildLuminaryRom();
    this.cpu = new AgcCpu({ traceCapacity: 128, channelWriteCapacity: 64 });
    this.physics = new LmPhysicsEngine(preset, { ...DEFAULT_PERTURBATIONS, ...perturbations });
    this.terrainMeta = getTerrainMeta();
    this.agcInterface = new AgcVehicleInterface(this.cpu);
    this.loadPreset(preset);
  }

  /** Reset vehicle, computer and records to a scenario. Who is at the controls does not change. */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.preset = preset;
    this.agcInterface.switches = {
      controlMode: CONTROL_MODE_FOR[this.operationMode],
      input: { ...NEUTRAL_INPUT },
    };
    this.tickResidualSec = 0;
    this.mctResidual = 0;
    this.lastKeypress = null;
    this.latchedRestartCount = 0;

    const vehicle = this.physics.loadPreset(preset);
    this.latestVehicle = vehicle;
    this.rendezvousRadar.reset(vehicle.missionTimeSec);
    this.crew.takeOver(vehicle.missionTimeSec);

    this.cpu.loadRom(this.rom);
    uplinkInitialState(this.cpu, preset, vehicle);
    this.agcInterface.pushSensors(vehicle, [0, 0, 0]);
    this.cpu.advanceMcts(250); // GOJAM

    const { progId, phase } = readProgramState(this.cpu);
    this.dap.reset();
    this.executive.reset(this.cpu);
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

  /** Dispatch a command from the person at the page and return the updated snapshot. */
  public handleCommand(cmd: SimCommand): ObservatorySnapshot {
    this.execute(cmd, "USER");
    return this.getSnapshot();
  }

  private execute(cmd: SimCommand, by: CrewKeypress["by"]): void {
    switch (cmd.type) {
      case "INIT":
        this.autoTimeScale = true;
        if (cmd.perturbations) {
          this.physics.setPerturbations(cmd.perturbations);
        }
        this.loadPreset(cmd.preset ?? this.preset);
        return;

      case "SET_PAUSED":
        this.paused = cmd.paused;
        return;

      case "SET_TIME_SCALE":
        this.autoTimeScale = false;
        this.timeScale = clamp(cmd.timeScale, 0.1, 16);
        return;

      case "SET_AUTO_TIME_SCALE":
        this.autoTimeScale = cmd.enabled;
        this.refreshAutoTimeScale();
        return;

      case "LOAD_PRESET":
        this.loadPreset(cmd.preset);
        return;

      case "STEP_SINGLE_CYCLE":
        this.stepSingleInstruction();
        return;

      case "STEP_FRAME":
        this.step(cmd.dtSec > 0 ? Math.max(cmd.dtSec, FIXED_TICK_SEC) : 0);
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

      case "SET_MANUAL_INPUT":
        Object.assign(this.agcInterface.switches.input, cmd.input);
        this.agcInterface.pushDiscretes(this.latestVehicle);
        return;

      case "SET_PERTURBATIONS":
        this.physics.setPerturbations(cmd.perturbations);
        return;

      case "INJECT_RR_OVERLOAD":
        this.rendezvousRadar.startTestBurst();
        this.refreshAutoTimeScale();
        return;

      case "REDESIGNATE_LPD": {
        this.agcInterface.clickLpd(cmd.downrangeClicks, cmd.crossrangeClicks);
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
        this.agcInterface.clickRod(cmd.deltaClicks);
        this.log.add(
          "PHASE",
          "info",
          "P66 ROD Click",
          `Vertical descent rate target set to ${readNavigation(this.cpu).rodCmdMps.toFixed(2)} m/s via HANDRUPT.`
        );
        return;
      }

      case "ENGAGE_P66":
        this.setControlMode("P66_ROD");
        for (const key of SELECT_P66_KEYS) {
          this.pressDskyKey(key, by);
        }
        return;

      case "ENGINE_STOP":
        this.agcInterface.switches.input.engineStop = true;
        this.agcInterface.pushDiscretes(this.latestVehicle);
        this.log.add("PROP", "warn", "ENGINE STOP", "Crew asserted DPS Engine Stop discrete.");
        return;
    }
  }

  /** Advance the AGC by exactly one instruction (for the cycle inspector). */
  public stepSingleInstruction(): ObservatorySnapshot {
    const t0 = performance.now();
    const entry = this.cpu.stepInstruction();
    this.observe();
    this.perf = {
      stepMs: performance.now() - t0,
      agcCyclesPerStep: entry.mctCost,
      fpsTarget: 60,
    };
    return this.getSnapshot();
  }

  /**
   * Advance by `dtSec` in fixed `FIXED_TICK_SEC` ticks. Whatever the caller's frame rate or
   * time warp, the tick sequence is the same, so the flight is too.
   */
  public step(dtSec: number): ObservatorySnapshot {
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
    return this.getSnapshot();
  }

  public isPaused(): boolean {
    return this.paused;
  }

  public getTimeScale(): number {
    return this.timeScale;
  }

  /** The AGC's own navigation estimate, for comparison with physics truth. */
  public getAgcNavStateDebug(): ReturnType<typeof readNavigation> {
    return readNavigation(this.cpu);
  }

  /** Build the complete immutable `ObservatorySnapshot` for UI and renderer. */
  public getSnapshot(): ObservatorySnapshot {
    const { phase, alarmCode, restartCount } = readProgramState(this.cpu);
    const klumpp = this.readGuidance();
    const vehicle = withTargetRanges(this.latestVehicle, klumpp.lpdTargetEnuM);
    const dap = this.dap.read(this.cpu);
    const { controlMode, input } = this.agcInterface.switches;

    return {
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
      agc: this.cpu.snapshot({
        waitlist: readWaitlist(this.cpu, this.rom),
        ...this.executive.read(this.cpu),
        restartCount,
        lastAlarmCode: alarmCode,
        erasableSampleCount: 256,
      }),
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

  private stepClosedLoopTick(dtSec: number): number {
    // 1. The crew looks at the panel and acts
    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: this.latestVehicle.missionTimeSec,
        progLampLit: this.cpu.dsky.getState().lamps.prog,
      };
      for (const action of this.crew.step(seen)) {
        this.execute(action, "CREW");
      }
    }

    // 2. The Rendezvous Radar steals memory cycles
    this.cpu.injectCycleSteal(
      this.rendezvousRadar.step(
        this.latestVehicle.missionTimeSec,
        dtSec,
        this.physics.getPerturbations().rrSlewAlarm1202
      )
    );

    // 3. AGC outputs drive the vehicle, and its sensors drive the AGC inputs
    const result = this.physics.step(dtSec, this.agcInterface.readActuators());
    this.latestVehicle = result.state;
    this.agcInterface.pushSensors(result.state, result.pipaDeltaPulses);

    // 4. The AGC runs for the same interval. Overshoot from the last instruction carries
    //    over, so its timers stay locked to physics time for the whole descent.
    this.mctResidual += dtSec / AGC_MCT_SEC;
    const { mctsAdvanced } = this.cpu.advanceMcts(Math.floor(this.mctResidual));
    this.mctResidual -= mctsAdvanced;

    this.observe();
    this.dap.record(this.cpu);
    this.executive.record(this.cpu, mctsAdvanced);
    this.log.recordPosition(result.state);
    return mctsAdvanced;
  }

  private pressDskyKey(key: DskyKey, by: CrewKeypress["by"]): void {
    this.agcInterface.pressDskyKey(key);
    this.keypressSeq += 1;
    this.lastKeypress = {
      seq: this.keypressSeq,
      key,
      missionTimeSec: this.latestVehicle.missionTimeSec,
      by,
    };
    this.observe();
    this.log.add("DSKY", "info", `DSKY Key: ${key}`, `Crew pressed ${key} on DSKY keypad.`);
  }

  /** Hand the controls between the scripted crew and the person at the page. */
  private setOperationMode(mode: OperationMode): void {
    this.operationMode = mode;
    Object.assign(this.agcInterface.switches.input, {
      pitchRateCmd: 0,
      rollRateCmd: 0,
      yawRateCmd: 0,
    });
    if (mode === "AUTO") {
      this.crew.takeOver(this.latestVehicle.missionTimeSec);
    }
    this.setControlMode(CONTROL_MODE_FOR[mode]);
  }

  private setControlMode(mode: ControlMode): void {
    this.agcInterface.switches.controlMode = mode;
    this.agcInterface.pushDiscretes(this.latestVehicle);
    this.log.add(
      "PHASE",
      "info",
      `Control Mode: ${mode}`,
      `Switched control authority to ${mode}.`
    );
  }

  private readGuidance() {
    const { boulderFieldAtLanding } = this.physics.getPerturbations();
    return readGuidance(this.cpu, this.latestVehicle, boulderFieldAtLanding);
  }

  /** Mirror the alarm onto the DSKY telemetry latch and log anything that changed. */
  private observe(): void {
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
    this.log.observe(program, this.latestVehicle);
  }

  private refreshAutoTimeScale(): void {
    if (!this.autoTimeScale) return;
    const { phase, alarmCode } = readProgramState(this.cpu);
    this.timeScale = computeAutoTimeScale(
      this.latestVehicle,
      phase,
      alarmCode,
      this.rendezvousRadar.isActive()
    );
  }
}
