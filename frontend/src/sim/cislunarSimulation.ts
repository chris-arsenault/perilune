/**
 * Closed-loop Apollo 11 Trans-Lunar Injection (TLI), Transposition/Docking/Extraction (TD&E),
 * Translunar Coast & Lunar Orbit Insertion (LOI-1) simulation (`CISLUNAR_LOI`).
 *
 * Extends `BaseStageSimulation` and implements deterministic dual-mode stepping:
 * - Active burns (`TLI_BURN`, `LOI_BURN`), `TDE_DOCKING`, `LUNAR_ORBIT`, fine warp (`<= 16x`),
 *   and within the LOI-1 approach window (`<= 210 s` before LOI-1 TIG): exact `FIXED_TICK_SEC`
 *   (`0.025 s`, 40 Hz) closed-loop Block II AGC ticks.
 * - High-warp unpowered `TRANSLUNAR_COAST` (`timeScale > 16` and far from LOI-1): deterministic
 *   `10.0 s` 3-body `physics.stepCoast(10.0)` substeps with periodic lightweight AGC monitor
 *   slices so DSKY telemetry stays live while stepping smoothly at up to `4096x` warp (< 50 ms/frame),
 *   clamping cleanly before the LOI-1 approach window so the sim ALWAYS resumes exact 40 Hz
 *   closed-loop AGC ticks well before LOI-1 slew & ignition.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { AgcCpu } from "../agc";
import {
  CISLUNAR_LOI_STAGE,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  LUNAR_SOI_RADIUS_M,
  SIVB_TLI_SPEC,
  ZERO_VEC3,
  type AgcRomImage,
  type CelestialBodyId,
  type CislunarEngineId,
  type CislunarScenarioPreset,
  type CislunarStackConfig,
  type CompanionBodyState,
  type GuidancePhase,
  type LvdcAuthority,
  type MissionEvent,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  AutomatedCrew,
  CISLUNAR_PROCEDURES,
  dapEquivalentStick,
  getActiveCislunarCrewCallout,
  gimbalEquivalentStick,
} from "../crew";
import { SaturnVLvdc, type LvdcTliSensors } from "../lvdc";
import {
  CislunarPhysicsEngine,
  NOMINAL_TLI_DV_MPS,
  vecDistance,
  vecNorm,
  type CislunarActuatorCommand,
  type CislunarStepResult,
} from "../physics";
import { BaseStageSimulation, FIXED_TICK_SEC, type StageComputerHandle } from "./baseSimulation";
import { CislunarComputerHarness } from "./cislunarComputerHarness";
import { CISLUNAR_LOI_APPROACH_LEAD_SEC, computeTimeToLoiIgnitionSec } from "./cislunarInterface";
import { FlightRecorder } from "./flightRecorder";
import { computeCislunarAutoTimeScale } from "./timeWarp";

const VALID_CISLUNAR_PRESETS: ReadonlySet<string> = new Set<CislunarScenarioPreset>([
  "TLI_FULL",
  "TLI_BURN",
  "TDE_DOCKING",
  "TRANSLUNAR_COAST",
  "LOI_BURN",
]);

/** Fixed 3-body coast substep size during high-warp translunar coast (s). */
const HIGH_WARP_COAST_SUBSTEP_SEC = 10.0;

/** Lead time before LOI-1 TIG at which high-warp coast ALWAYS hands back to 40 Hz closed-loop ticks (s). */
const COAST_EXIT_BEFORE_LOI_SEC = CISLUNAR_LOI_APPROACH_LEAD_SEC + 30; // 210 s (> 60 s margin)

/** Coast time between lightweight AGC monitor updates during high-warp coast (s). */
const COAST_AGC_MONITOR_INTERVAL_SEC = 60.0;

/** Lightweight AGC monitor MCT slice executed per coast monitor interval (~11.7 ms AGC time). */
const COAST_AGC_MONITOR_MCTS = 1_000;

/** Deterministic fixed-tick interval for refreshing 3-body perilune predictor during active 40 Hz ticks (s). */
const ACTIVE_PREDICT_INTERVAL_SEC = 5.0;

/** Deterministic sim-time interval for refreshing 3-body perilune predictor during deep coast (s). */
const COAST_PREDICT_INTERVAL_DEEP_SEC = 600.0;

/** Deterministic sim-time interval for refreshing 3-body perilune predictor inside Lunar SOI coast (s). */
const COAST_PREDICT_INTERVAL_SOI_SEC = 60.0;

function coerceCislunarPreset(preset?: SimScenarioPreset): CislunarScenarioPreset {
  if (preset && VALID_CISLUNAR_PRESETS.has(preset)) {
    return preset as CislunarScenarioPreset;
  }
  return "TLI_FULL";
}

export class CislunarSimulation extends BaseStageSimulation {
  public readonly stage: MissionStageDescriptor = CISLUNAR_LOI_STAGE;
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly physics: CislunarPhysicsEngine;
  public readonly terrainMeta: TerrainPatchMeta | null = null;

  private readonly computer: CislunarComputerHarness;
  private readonly lvdc = new SaturnVLvdc();
  private readonly crew = new AutomatedCrew(CISLUNAR_PROCEDURES);
  private readonly recorder = new FlightRecorder({
    idPrefix: "cislunar-evt",
    maxEvents: 80,
    maxHistoryPoints: 500,
    minSpacingFn: (posEciM) => {
      const rE = vecNorm(posEciM);
      if (rE < 15_000_000) return 50_000; // 50 km near Earth / TLI
      if (rE > 320_000_000) return 100_000; // 100 km approaching/orbiting Moon
      return 2_000_000; // 2,000 km across deep cislunar space
    },
  });

  private preset: CislunarScenarioPreset = "TLI_FULL";
  private latestStep!: CislunarStepResult;
  private cachedPredictedArc: readonly Vec3[] = [];
  private simTimeSincePredictSec = 0;
  private coastAgcAccumSec = 0;
  private lvdcSeco2HandedOff = false;

  // Mission event transition observers
  private prevPhase: GuidancePhase = "TLI_BURN";
  private prevEngineIgnited = false;
  private prevActiveEngine: CislunarEngineId = "NONE";
  private prevStackConfig: CislunarStackConfig = "SIVB_STACK";
  private prevDominantBody: CelestialBodyId = "EARTH";
  private prevLosBehindMoon = false;

  constructor(
    preset: SimScenarioPreset = "TLI_FULL",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    super();
    this.computer = new CislunarComputerHarness();
    this.rom = this.computer.rom;
    this.cpu = this.computer.cpu;
    const cislunarPreset = coerceCislunarPreset(preset);
    this.physics = new CislunarPhysicsEngine(cislunarPreset, {
      ...DEFAULT_PERTURBATIONS,
      ...perturbations,
    });
    this.loadPreset(cislunarPreset);
  }

  /** Reset 3-body cislunar physics, Colossus AGC, and logs to one of the 5 cislunar presets. */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    const cislunarPreset = coerceCislunarPreset(preset);
    this.preset = cislunarPreset;
    this.computer.resetSwitches(this.stage.defaultControlMode[this.operationMode]);
    this.resetTickAccumulators();
    this.simTimeSincePredictSec = 0;
    this.coastAgcAccumSec = 0;

    const stepRes = this.physics.loadPreset(cislunarPreset);
    this.latestStep = stepRes;
    this.cachedPredictedArc = this.physics.predictTrajectory(80).pointsEciM;

    this.lvdc.resetForTli(
      cislunarPreset,
      stepRes.state.positionEnuM,
      stepRes.state.velocityEnuMps,
      NOMINAL_TLI_DV_MPS
    );
    this.lvdcSeco2HandedOff = stepRes.cislunar.stackConfig !== "SIVB_STACK";
    this.crew.takeOver(stepRes.state.missionTimeSec);

    const { progId, phase } = this.computer.resetWithUplink(
      cislunarPreset,
      stepRes.state,
      [0, 0, 0],
      stepRes.cislunar
    );

    this.recorder.reset(stepRes.state.positionEnuM);
    this.prevPhase = phase;
    this.prevEngineIgnited = stepRes.cislunar.engineIgnited;
    this.prevActiveEngine = stepRes.cislunar.engineIgnited ? stepRes.cislunar.activeEngine : "NONE";
    this.prevStackConfig = stepRes.cislunar.stackConfig;
    this.prevDominantBody = stepRes.cislunar.dominantBody;
    this.prevLosBehindMoon = stepRes.cislunar.losBehindMoon;

    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${cislunarPreset}`,
      `CMC ${this.rom.name} initialized in P${String(progId).padStart(2, "0")} (${stepRes.cislunar.stackConfig}) at T+${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );

    this.refreshAutoTimeScale();
    return this.getSnapshot();
  }

  /**
   * Dual-mode deterministic stepping:
   * - Runs exact `FIXED_TICK_SEC` (`0.025 s`) closed-loop Block II AGC ticks during all powered
   *   burns, TD&E docking, Lunar Orbit, fine warp (`<= 16x`), and within `210 s` of LOI-1 TIG.
   * - Runs deterministic `10.0 s` 3-body `physics.stepCoast(10.0)` substeps during high-warp
   *   unpowered `TRANSLUNAR_COAST`, clamping cleanly before the LOI-1 approach window.
   */
  public override step(dtSec: number): ObservatorySnapshot {
    const t0 = performance.now();
    if (dtSec > 0) {
      let remaining = dtSec;
      let totalMcts = 0;

      while (remaining > 1e-12) {
        const { phase } = this.computer.readProgramState();
        const c = this.latestStep.cislunar;
        const tLoiIgn = computeTimeToLoiIgnitionSec(c);
        const canHighWarpCoast =
          phase === "TRANSLUNAR_COAST" &&
          this.timeScale > 16 &&
          (tLoiIgn === null || tLoiIgn > COAST_EXIT_BEFORE_LOI_SEC);

        if (canHighWarpCoast) {
          // Determine safe coast budget so we NEVER overshoot the LOI-1 approach handoff boundary
          const maxBeforeLoi =
            tLoiIgn !== null ? Math.max(0, tLoiIgn - COAST_EXIT_BEFORE_LOI_SEC) : remaining;
          const coastBudget = Math.min(remaining, maxBeforeLoi);

          if (coastBudget >= HIGH_WARP_COAST_SUBSTEP_SEC - 1e-9) {
            const h = HIGH_WARP_COAST_SUBSTEP_SEC;
            totalMcts += this.stepHighWarpCoastSubstep(h);
            remaining -= h;
            this.refreshAutoTimeScale();
            continue;
          }

          if (coastBudget > 1e-6) {
            const hitLoiBoundary =
              tLoiIgn !== null && tLoiIgn - coastBudget <= COAST_EXIT_BEFORE_LOI_SEC + 1e-6;
            totalMcts += this.stepHighWarpCoastSubstep(coastBudget);
            remaining -= coastBudget;
            if (hitLoiBoundary) {
              // Refresh exact 3-body perilune prediction right at the LOI approach handoff!
              this.refreshPredictedTrajectory(true);
            }
            this.refreshAutoTimeScale();
            // If AUTO time warp stepped down for LOI approach, yield cleanly to avoid a
            // single massive frame running 100+ s of 40 Hz ticks in one wall-clock frame
            if (this.autoTimeScale && this.timeScale <= 16) {
              break;
            }
            continue;
          }

          // Reached exact LOI approach handoff boundary
          this.refreshPredictedTrajectory(true);
          this.refreshAutoTimeScale();
          if (this.autoTimeScale && this.timeScale <= 16) {
            break;
          }
        }

        // Exact 40 Hz (`FIXED_TICK_SEC = 0.025 s`) closed-loop Block II AGC stepping
        this.tickResidualSec += remaining;
        remaining = 0;
        while (this.tickResidualSec >= FIXED_TICK_SEC - 1e-12) {
          this.tickResidualSec = Math.max(0, this.tickResidualSec - FIXED_TICK_SEC);
          totalMcts += this.stepClosedLoopTick(FIXED_TICK_SEC);

          // If we just transitioned into high-warp TRANSLUNAR_COAST mid-call, hand off cleanly
          const postPhase = this.computer.readProgramState().phase;
          if (
            postPhase === "TRANSLUNAR_COAST" &&
            this.tickResidualSec >= HIGH_WARP_COAST_SUBSTEP_SEC
          ) {
            this.refreshAutoTimeScale();
            if (this.timeScale > 16) {
              remaining = this.tickResidualSec;
              this.tickResidualSec = 0;
              break;
            }
          }
        }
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

  /** Diagnostic accessor for the AGC's own onboard cislunar guidance state. */
  public getAgcGuidanceDebug(): ReturnType<CislunarComputerHarness["readCislunarGuidanceDebug"]> {
    return this.computer.readCislunarGuidanceDebug();
  }

  public getSnapshot(): ObservatorySnapshot {
    const { phase } = this.computer.readProgramState();
    const vehicle = this.latestStep.state;
    const cislunar = this.latestStep.cislunar;
    const companionBodies: readonly CompanionBodyState[] = this.latestStep.companionBodies;
    const klumpp = this.computer.readGuidance(vehicle, cislunar);
    const dap = this.computer.readDap();
    const { controlMode, input } = this.computer.switches;
    const authority = this.getLvdcAuthority();

    const gimbalMaxRad =
      cislunar.activeEngine === "J2_TLI"
        ? SIVB_TLI_SPEC.gimbalMaxRad
        : cislunar.activeEngine === "SPS"
          ? CSM_SPEC.spsGimbalMaxRad
          : 0;
    const autoStick =
      cislunar.engineIgnited && gimbalMaxRad > 0
        ? gimbalEquivalentStick(
            cislunar.gimbalPitchRad,
            cislunar.gimbalYawRad,
            gimbalMaxRad,
            dap.roll
          )
        : dapEquivalentStick(dap);

    return {
      stage: this.stage,
      companionBodies,
      cislunar,
      lvdc: this.lvdc.getSnapshot(authority),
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
            ? autoStick
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.recorder.getEvents(),
      activeCrewCallout: getActiveCislunarCrewCallout(vehicle.missionTimeSec),
      trajectoryHistoryEnuM: this.recorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: this.cachedPredictedArc,
      perf: { ...this.perf },
    };
  }

  protected getComputer(): StageComputerHandle {
    return this.computer;
  }

  protected getActiveVehicle(): VehicleState6Dof {
    return this.latestStep.state;
  }

  protected getCurrentPreset(): SimScenarioPreset {
    return this.preset;
  }

  protected setPerturbations(perturbations: Partial<PerturbationConfig>): void {
    this.physics.setPerturbations(perturbations);
    this.refreshPredictedTrajectory(true);
  }

  protected recordEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    this.recorder.addEvent(this.latestStep.state.missionTimeSec, kind, severity, title, detail);
  }

  protected override onOperationModeChanged(mode: OperationMode): void {
    if (mode === "AUTO") {
      this.crew.takeOver(this.latestStep.state.missionTimeSec);
    }
    if (this.latestStep.cislunar.stackConfig === "SIVB_STACK") {
      if (mode === "AUTO") {
        this.recordEvent(
          "PHASE",
          "info",
          "LVDC PRIMARY AUTHORITY",
          "S-IVB TLI steering authority returned to IBM Saturn V LVDC."
        );
      } else {
        this.recordEvent(
          "PHASE",
          "warn",
          "CMC BACKUP AUTHORITY",
          "S-IVB TLI steering authority switched to Block II AGC (CMC) manual backup."
        );
      }
    }
  }

  protected stepClosedLoopTick(dtSec: number): number {
    // 1. Scripted Apollo 11 crew operates the CMC DSKY in AUTO
    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: this.latestStep.state.missionTimeSec,
        progLampLit: this.computer.isProgLampLit(),
      };
      for (const action of this.crew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    // 2. IBM LVDC + ST-124M runs while attached to S-IVB (sticky DETACHED once CSM separates)
    const authority = this.getLvdcAuthority();
    const curState = this.latestStep.state;
    const curCislunar = this.latestStep.cislunar;
    const tliSensors: LvdcTliSensors = {
      missionTimeSec: curState.missionTimeSec,
      stackConfig: curCislunar.stackConfig,
      s4bPropellantKg: curCislunar.s4bPropellantKg,
      attitude: curState.attitude,
      angularVelocityBodyRadPerSec: curState.angularVelocityBodyRadPerSec,
      sensedSpecificForceBodyMps2: curState.imu.sensedAccelBodyMps2,
      engineStopDiscrete: this.computer.switches.input.engineStop,
    };
    const lvdcCmd = this.lvdc.stepTli(dtSec, tliSensors, authority);
    const lvdcSnap = this.lvdc.getSnapshot(authority);

    if (authority === "LVDC_PRIMARY" && lvdcCmd.seco2Complete) {
      this.lvdcSeco2HandedOff = true;
    }

    // 3. Authentic S-IVB -> CSM handoff mux:
    //    - LVDC_PRIMARY prior to SECO-2: IBM LVDC commands J-2 ignition, prograde TVC & VG cutoff.
    //    - Brief <= 100 ms SECO-2 handoff window: hold J-2 off until AGC P15 sees CH33 LVDC_SECO2 -> P20.
    //    - CMC_BACKUP (MANUAL) or DETACHED / P20+: 100% Block II AGC command.
    const agcActuator = this.computer.readActuators();
    const agcPhase = this.computer.readProgramState().phase;
    let actuatorCmd: CislunarActuatorCommand;

    if (authority === "LVDC_PRIMARY" && !this.lvdcSeco2HandedOff) {
      actuatorCmd = {
        engineId: lvdcCmd.engineId,
        ignited: lvdcCmd.ignited,
        gimbalPitchRad: lvdcCmd.gimbalPitchRad,
        gimbalYawRad: lvdcCmd.gimbalYawRad,
        rcsTorqueCmdBodyNm: lvdcCmd.rcsTorqueCmdBodyNm,
        rcsTranslationCmdBodyN: ZERO_VEC3,
        vgoMps: lvdcSnap.velocityToGoMps,
      };
    } else if (authority === "LVDC_PRIMARY" && this.lvdcSeco2HandedOff && agcPhase === "TLI_BURN") {
      actuatorCmd = {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        rcsTranslationCmdBodyN: ZERO_VEC3,
        vgoMps: 0,
      };
    } else {
      actuatorCmd = agcActuator;
    }

    // 4. Step 6-DOF 3-body cislunar physics
    const result = this.physics.step(dtSec, actuatorCmd);
    this.latestStep = result;

    // 5. Refresh 3-body perilune prediction at deterministic sim-time intervals
    this.simTimeSincePredictSec += dtSec;
    if (this.simTimeSincePredictSec >= ACTIVE_PREDICT_INTERVAL_SEC - 1e-9) {
      this.refreshPredictedTrajectory(false);
    }

    // 6. Push PIPA pulses, CMC orbital-plane CDU angles & discretes (including IU LVDC_SECO2) to AGC
    this.computer.pushSensors(
      this.latestStep.state,
      result.pipaDeltaPulses,
      this.latestStep.cislunar,
      this.lvdcSeco2HandedOff
    );

    // 7. Advance Block II AGC CPU by exact matching MCTs with fractional carry
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);

    this.observe();
    this.computer.recordTelemetry(mctsAdvanced);
    this.recorder.recordPosition(result.state.positionEnuM);
    return mctsAdvanced;
  }

  private getLvdcAuthority(): LvdcAuthority {
    if (this.latestStep.cislunar.stackConfig !== "SIVB_STACK") {
      return "DETACHED";
    }
    return this.operationMode === "AUTO" ? "LVDC_PRIMARY" : "CMC_BACKUP";
  }

  /** Step a single deterministic high-warp 3-body coast substep with periodic AGC monitoring. */
  private stepHighWarpCoastSubstep(hSec: number): number {
    const ptcActive = this.latestStep.cislunar.moonDistanceM > LUNAR_SOI_RADIUS_M;
    const result = this.physics.stepCoast(hSec, { ptcRollActive: ptcActive });
    this.latestStep = result;

    // Ensure IBM LVDC remains cleanly DETACHED during Translunar Coast
    if (this.lvdc.getSnapshot("DETACHED").mode !== "DETACHED") {
      this.lvdc.stepTli(
        0,
        {
          missionTimeSec: result.state.missionTimeSec,
          stackConfig: result.cislunar.stackConfig,
          s4bPropellantKg: result.cislunar.s4bPropellantKg,
          attitude: result.state.attitude,
          angularVelocityBodyRadPerSec: result.state.angularVelocityBodyRadPerSec,
          sensedSpecificForceBodyMps2: result.state.imu.sensedAccelBodyMps2,
          engineStopDiscrete: this.computer.switches.input.engineStop,
        },
        "DETACHED"
      );
    }

    // Skip deep-coast preset procedures (e.g. T+1802 s TD&E preset monitor) while preserving
    // the pre-LOI V16 N40 E procedure at T+267,560 s well before exiting high-warp coast.
    if (this.operationMode === "AUTO") {
      const tLoiIgn = computeTimeToLoiIgnitionSec(result.cislunar);
      if (tLoiIgn === null || tLoiIgn > 600) {
        this.crew.takeOver(result.state.missionTimeSec);
      }
    }

    // Refresh 3-body trajectory predictor deterministically by sim time
    this.simTimeSincePredictSec += hSec;
    const predictInterval =
      result.cislunar.moonDistanceM < LUNAR_SOI_RADIUS_M
        ? COAST_PREDICT_INTERVAL_SOI_SEC
        : COAST_PREDICT_INTERVAL_DEEP_SEC;
    if (this.simTimeSincePredictSec >= predictInterval - 1e-9) {
      this.refreshPredictedTrajectory(false);
    }

    // Run lightweight AGC monitor slice periodically so DSKY V06 N62/N40 stays live during 74h coast
    let mctsAdvanced = 0;
    this.coastAgcAccumSec += hSec;
    if (this.coastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.coastAgcAccumSec = 0;
      this.computer.pushSensors(
        this.latestStep.state,
        [0, 0, 0],
        this.latestStep.cislunar,
        this.lvdcSeco2HandedOff
      );
      mctsAdvanced = this.computer.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.computer.recordTelemetry(mctsAdvanced);
    }

    this.observe();
    this.recorder.recordPosition(result.state.positionEnuM);
    return mctsAdvanced;
  }

  private refreshPredictedTrajectory(forceSnapshotSync: boolean): void {
    this.simTimeSincePredictSec = 0;
    const pred = this.physics.predictTrajectory(80);
    this.cachedPredictedArc = pred.pointsEciM;
    if (forceSnapshotSync || this.latestStep) {
      this.latestStep = this.physics.getSnapshot(false);
    }
  }

  protected observe(): void {
    const program = this.computer.syncDisplayAlarms();
    const v = this.latestStep.state;
    const c = this.latestStep.cislunar;

    // Engine ignition / cutoff transitions
    if (c.engineIgnited && !this.prevEngineIgnited) {
      this.prevActiveEngine = c.activeEngine;
      const label =
        c.activeEngine === "J2_TLI" ? "TLI IGNITION — S-IVB J-2" : "LOI-1 IGNITION — AJ10-137 SPS";
      this.recordEvent(
        "PROP",
        "success",
        label,
        `${c.activeEngine} ignited at T+${v.missionTimeSec.toFixed(1)} s (${(c.engineThrustN / 1000).toFixed(1)} kN thrust).`
      );
    } else if (c.engineIgnited) {
      this.prevActiveEngine = c.activeEngine;
    } else if (!c.engineIgnited && this.prevEngineIgnited) {
      const label =
        this.prevActiveEngine === "J2_TLI"
          ? "SECO-2 — TRANSLUNAR INJECTION COMPLETE"
          : "SPS SECO — LUNAR ORBIT CAPTURE";
      this.recordEvent(
        "PROP",
        "success",
        label,
        `Closed-loop PIPA VG cutoff at T+${v.missionTimeSec.toFixed(1)} s, Earth speed ${c.earthSpeedMps.toFixed(1)} m/s.`
      );
      this.prevActiveEngine = "NONE";
      this.refreshPredictedTrajectory(true);
    }
    this.prevEngineIgnited = c.engineIgnited;

    // Stack configuration transitions (TD&E separation & LM hard dock)
    if (c.stackConfig !== this.prevStackConfig) {
      if (c.stackConfig === "CSM_FREE_TDE") {
        this.recordEvent(
          "STAGE",
          "info",
          "CSM SEPARATION & SLA DEPLOY",
          "4 SLA petal panels deployed; CSM Columbia pitching 180 deg for LM-5 Eagle extraction."
        );
      } else if (c.stackConfig === "CSM_LM_DOCKED") {
        this.recordEvent(
          "STAGE",
          "success",
          "LM-5 EAGLE HARD-DOCKED",
          "Capture latch confirmed; Columbia + Eagle extracting away from spent S-IVB-506."
        );
      }
      this.prevStackConfig = c.stackConfig;
    }

    // Lunar SOI crossing
    if (c.dominantBody !== this.prevDominantBody) {
      if (c.dominantBody === "MOON") {
        const moonDistKm = (vecDistance(v.positionEnuM, c.moonPositionEciM) / 1000).toFixed(0);
        this.recordEvent(
          "PHASE",
          "success",
          "LUNAR SPHERE OF INFLUENCE",
          `Entered Lunar SOI at ${moonDistKm} km from Moon; Moon gravity now dominant.`
        );
      }
      this.prevDominantBody = c.dominantBody;
    }

    // Far-side Earth LOS entry / AOS exit
    if (c.losBehindMoon !== this.prevLosBehindMoon) {
      if (c.losBehindMoon) {
        this.recordEvent(
          "PHASE",
          "warn",
          "LOSS OF SIGNAL (FAR SIDE)",
          "Passed behind the Moon — Earth occulted; CMC P40 flying autonomous LOI-1."
        );
      } else {
        this.recordEvent(
          "PHASE",
          "info",
          "ACQUISITION OF SIGNAL (AOS)",
          "Emerged from behind the Moon — Earth telemetry link restored."
        );
      }
      this.prevLosBehindMoon = c.losBehindMoon;
    }

    // Guidance phase changes
    if (program.phase !== this.prevPhase) {
      if (program.phase === "LUNAR_ORBIT") {
        this.recordEvent(
          "PHASE",
          "success",
          "LUNAR ORBIT ACHIEVED",
          `Captured into closed lunar orbit at alt ${(c.moonAltitudeM / 1000).toFixed(1)} km, SPS prop ${Math.round(c.spsPropellantKg)} kg remaining.`
        );
      } else if (program.phase === "LOI_BURN") {
        this.recordEvent(
          "PHASE",
          "info",
          "CMC PROGRAM P40 — LOI-1",
          "Autonomous retrograde slew and AJ10-137 SPS lunar orbit insertion initiated."
        );
      } else if (program.phase === "TRANSLUNAR_COAST") {
        this.recordEvent(
          "PHASE",
          "info",
          "TRANSLUNAR COAST (PTC ROLL)",
          "CMC Program P00 monitoring 74-hour free-return coast in Passive Thermal Control."
        );
      }
      this.prevPhase = program.phase;
    }
  }

  protected refreshAutoTimeScale(): void {
    if (!this.autoTimeScale) return;
    const { phase, alarmCode } = this.computer.readProgramState();
    this.timeScale = computeCislunarAutoTimeScale(
      this.latestStep.state,
      this.latestStep.cislunar,
      phase,
      alarmCode
    );
  }
}
