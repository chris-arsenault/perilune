/**
 * Closed-loop Apollo 11 Saturn V (SA-506) Launch to Earth Parking Orbit simulation.
 *
 * Orchestrates the exact 40 Hz (`0.025 s`) deterministic closed loop between:
 * - `SaturnVPhysicsEngine` (6-DOF rigid-body Earth ascent, US-76 atmosphere, transonic aero,
 *   3-stage ambient-pressure propulsion, ballistic companion spent stages, PIPA/CDU sensors)
 * - `LaunchComputerHarness` (Block II `AgcCpu` executing clean-room `COLOSSUS-249-PERILUNE`
 *   Program `P11` + Vacuum IGM + 10 Hz TVC DAP strictly across hardware I/O channels)
 * - `getActiveLaunchCrewCallout` (authentic Apollo 11 SA-506 air-to-ground voice tape)
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { AgcCpu } from "../agc";
import {
  AGC_MCT_SEC,
  DEFAULT_PERTURBATIONS,
  EARTH_RADIUS,
  KSC_LC39A_FRAME,
  LAUNCH_TLI_STAGE,
  ZERO_VEC3,
  type AgcRomImage,
  type CompanionBodyState,
  type ControlMode,
  type CrewKeypress,
  type DskyKey,
  type GuidancePhase,
  type LaunchScenarioPreset,
  type LaunchVehicleTelemetry,
  type MissionEvent,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type SaturnVStageIndex,
  type SimCommand,
  type SimPerfStats,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { getActiveLaunchCrewCallout } from "../crew";
import {
  clamp,
  computeEarthGravityEnu,
  getEarthAltitudeM,
  quatRotateVec,
  SaturnVPhysicsEngine,
  vecDistance,
  type SaturnVStepResult,
} from "../physics";
import { LaunchComputerHarness } from "./launchComputerHarness";
import { FIXED_TICK_SEC } from "./missionSimulation";
import type { MissionStageController } from "./stageDirector";
import { computeLaunchAutoTimeScale } from "./timeWarp";

const MAX_HISTORY_POINTS = 400;
const MAX_MISSION_EVENTS = 80;
const PREDICTED_ARC_POINTS = 64;

const VALID_LAUNCH_PRESETS: ReadonlySet<string> = new Set<LaunchScenarioPreset>([
  "LAUNCH_FULL",
  "MAX_Q",
  "STAGING_S1C",
  "SII_BURN",
  "ORBIT_INSERT",
]);

function coerceLaunchPreset(preset?: SimScenarioPreset): LaunchScenarioPreset {
  if (preset && VALID_LAUNCH_PRESETS.has(preset)) {
    return preset as LaunchScenarioPreset;
  }
  return "LAUNCH_FULL";
}

/** Flat KSC LC-39A coastal datum metadata satisfying the shared `MissionStageController` contract. */
const KSC_LAUNCH_TERRAIN_META: TerrainPatchMeta = {
  originLatDeg: KSC_LC39A_FRAME.latDeg,
  originLonDeg: KSC_LC39A_FRAME.lonDeg,
  boundsMinEnuM: [-10_000, -10_000],
  boundsMaxEnuM: [10_000, 10_000],
  craters: [],
  nominalLandingSiteEnuM: ZERO_VEC3,
  actualTranquilityBaseEnuM: ZERO_VEC3,
};

/** Control mode each operator starts from during launch. */
const LAUNCH_CONTROL_MODE_FOR: Record<OperationMode, ControlMode> = {
  AUTO: "PGNS_AUTO",
  MANUAL: "MANUAL_DIRECT",
};

/**
 * Project forward ascent/orbital trajectory in rotating `EARTH_KSC_ENU` for 3D preview.
 *
 * - During active powered boost (`activeStage < 4` with engines burning), integrates a smooth
 *   64-step powered ascent curve along the thrust/gravity-turn vector (avoiding ugly zero-thrust
 *   hairpin fallback spikes right off LC-39A).
 * - In Earth Parking Orbit (`activeStage === 4`) or unpowered coast, integrates an exact
 *   64-step rotating-frame RK4 Keplerian arc over 900 s.
 */
function predictLaunchOrbitalArc(
  vehicle: VehicleState6Dof,
  launch: LaunchVehicleTelemetry,
  perturbations: PerturbationConfig
): Vec3[] {
  const points: Vec3[] = [vehicle.positionEnuM];
  let px = vehicle.positionEnuM[0];
  let py = vehicle.positionEnuM[1];
  let pz = vehicle.positionEnuM[2];
  let vx = vehicle.velocityEnuMps[0];
  let vy = vehicle.velocityEnuMps[1];
  let vz = vehicle.velocityEnuMps[2];

  if (!launch.holdDownReleased) {
    return points;
  }

  const poweredBoost =
    launch.activeStage < 4 &&
    launch.enginesActive > 0 &&
    launch.engineThrustN > 1_000 &&
    vehicle.mass.totalMassKg > 1_000;

  if (!poweredBoost && Math.hypot(vx, vy, vz) < 10) {
    return points;
  }

  const horizonSec = poweredBoost
    ? launch.activeStage === 1
      ? 45
      : launch.activeStage === 2
        ? 90
        : 120
    : launch.activeStage === 4
      ? 900
      : 180;
  const h = horizonSec / PREDICTED_ARC_POINTS;
  const halfH = 0.5 * h;
  const w6 = h / 6;

  // Initial body +Z thrust direction in ENU and constant propellant burn rate for powered preview
  const bodyZEnu = quatRotateVec(vehicle.attitude, [0, 0, 1]);
  const bMag = Math.hypot(bodyZEnu[0], bodyZEnu[1], bodyZEnu[2]);
  const thrustDir0: Vec3 =
    bMag > 1e-6 ? [bodyZEnu[0] / bMag, bodyZEnu[1] / bMag, bodyZEnu[2] / bMag] : [0, 0, 1];
  const m0 = Math.max(1_000, vehicle.mass.totalMassKg);
  const dryFloor = Math.max(1_000, m0 - Math.max(0, launch.stagePropellantKg));
  const mdot =
    poweredBoost && launch.engineIspSec > 10
      ? launch.engineThrustN / (launch.engineIspSec * 9.80665)
      : 0;

  const evalAccel = (p: Vec3, v: Vec3, tElapsed: number): Vec3 => {
    const g = computeEarthGravityEnu(p, v, perturbations);
    if (!poweredBoost) {
      return g;
    }
    const mNow = Math.max(dryFloor, m0 - mdot * tElapsed);
    if (mNow <= dryFloor + 1) {
      return g;
    }
    const aThrust = launch.engineThrustN / mNow;
    // Blend gently from current body thrust axis toward prograde flight-path vector
    // so early S-IC vertical boost curves gracefully along the gravity turn.
    const vMag = Math.hypot(v[0], v[1], v[2]);
    let dx = thrustDir0[0];
    let dy = thrustDir0[1];
    let dz = thrustDir0[2];
    if (vMag > 25) {
      const blend = clamp(tElapsed / horizonSec, 0, 1) * (launch.activeStage === 1 ? 0.55 : 0.35);
      dx = dx * (1 - blend) + (v[0] / vMag) * blend;
      dy = dy * (1 - blend) + (v[1] / vMag) * blend;
      dz = dz * (1 - blend) + (v[2] / vMag) * blend;
      const dMag = Math.hypot(dx, dy, dz);
      if (dMag > 1e-6) {
        dx /= dMag;
        dy /= dMag;
        dz /= dMag;
      }
    }
    return [g[0] + dx * aThrust, g[1] + dy * aThrust, g[2] + dz * aThrust];
  };

  for (let i = 0; i < PREDICTED_ARC_POINTS; i++) {
    const t0 = i * h;
    const a1 = evalAccel([px, py, pz], [vx, vy, vz], t0);

    const p2x = px + halfH * vx;
    const p2y = py + halfH * vy;
    const p2z = pz + halfH * vz;
    const v2x = vx + halfH * a1[0];
    const v2y = vy + halfH * a1[1];
    const v2z = vz + halfH * a1[2];
    const a2 = evalAccel([p2x, p2y, p2z], [v2x, v2y, v2z], t0 + halfH);

    const p3x = px + halfH * v2x;
    const p3y = py + halfH * v2y;
    const p3z = pz + halfH * v2z;
    const v3x = vx + halfH * a2[0];
    const v3y = vy + halfH * a2[1];
    const v3z = vz + halfH * a2[2];
    const a3 = evalAccel([p3x, p3y, p3z], [v3x, v3y, v3z], t0 + halfH);

    const p4x = px + h * v3x;
    const p4y = py + h * v3y;
    const p4z = pz + h * v3z;
    const v4x = vx + h * a3[0];
    const v4y = vy + h * a3[1];
    const v4z = vz + h * a3[2];
    const a4 = evalAccel([p4x, p4y, p4z], [v4x, v4y, v4z], t0 + h);

    px += w6 * (vx + 2 * v2x + 2 * v3x + v4x);
    py += w6 * (vy + 2 * v2y + 2 * v3y + v4y);
    pz += w6 * (vz + 2 * v2z + 2 * v3z + v4z);
    vx += w6 * (a1[0] + 2 * a2[0] + 2 * a3[0] + a4[0]);
    vy += w6 * (a1[1] + 2 * a2[1] + 2 * a3[1] + a4[1]);
    vz += w6 * (a1[2] + 2 * a2[2] + 2 * a3[2] + a4[2]);

    const r = Math.hypot(px, py, pz + EARTH_RADIUS);
    if (r < EARTH_RADIUS) {
      const scale = EARTH_RADIUS / Math.max(1, r);
      points.push([px * scale, py * scale, (pz + EARTH_RADIUS) * scale - EARTH_RADIUS]);
      break;
    }
    points.push([px, py, pz]);
  }
  return points;
}

export class LaunchSimulation implements MissionStageController {
  public readonly stage: MissionStageDescriptor = LAUNCH_TLI_STAGE;
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly physics: SaturnVPhysicsEngine;
  public readonly terrainMeta: TerrainPatchMeta = KSC_LAUNCH_TERRAIN_META;

  private readonly computer: LaunchComputerHarness;

  private preset: LaunchScenarioPreset = "LAUNCH_FULL";
  private operationMode: OperationMode = "AUTO";
  private paused = false;
  private timeScale = 1;
  private autoTimeScale = true;

  private latestStep!: SaturnVStepResult;
  private lastKeypress: CrewKeypress | null = null;
  private keypressSeq = 0;

  // Deterministic fixed-timestep & fractional MCT accumulators
  private tickResidualSec = 0;
  private mctResidual = 0;

  // Mission event log & ascent path history
  private eventSeq = 0;
  private events: MissionEvent[] = [];
  private trajectoryHistoryEnuM: Vec3[] = [];
  private prevStage: SaturnVStageIndex = 1;
  private prevPhase: GuidancePhase = "S1C_BOOST";
  private prevHoldDownReleased = false;
  private prevTowerCleared = false;
  private prevCenterCutoff = false;
  private prevInterstageAttached = true;
  private prevLesAttached = true;
  private maxQLogged = false;

  private perf: SimPerfStats = { stepMs: 0, agcCyclesPerStep: 0, fpsTarget: 60 };

  constructor(
    preset: SimScenarioPreset = "LAUNCH_FULL",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    this.computer = new LaunchComputerHarness();
    this.rom = this.computer.rom;
    this.cpu = this.computer.cpu;
    const launchPreset = coerceLaunchPreset(preset);
    this.physics = new SaturnVPhysicsEngine(launchPreset, {
      ...DEFAULT_PERTURBATIONS,
      ...perturbations,
    });
    this.loadPreset(launchPreset);
  }

  /** Reset Saturn V physics, Colossus AGC, and logs to a launch scenario preset. */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    const launchPreset = coerceLaunchPreset(preset);
    this.preset = launchPreset;
    this.computer.resetSwitches(LAUNCH_CONTROL_MODE_FOR[this.operationMode]);
    this.tickResidualSec = 0;
    this.mctResidual = 0;
    this.lastKeypress = null;

    const stepRes = this.physics.loadPreset(launchPreset);
    this.latestStep = stepRes;

    const { progId, phase } = this.computer.resetWithUplink(
      launchPreset,
      stepRes.state,
      [0, 0, 0],
      stepRes.launch
    );

    this.eventSeq = 0;
    this.events = [];
    this.trajectoryHistoryEnuM = [stepRes.state.positionEnuM];
    this.prevStage = stepRes.launch.activeStage;
    this.prevPhase = phase;
    this.prevHoldDownReleased = stepRes.launch.holdDownReleased;
    this.prevTowerCleared = stepRes.launch.towerCleared;
    this.prevCenterCutoff = stepRes.launch.centerEngineCutoff;
    this.prevInterstageAttached = stepRes.launch.interstageAttached;
    this.prevLesAttached = stepRes.launch.lesAttached;
    this.maxQLogged = stepRes.state.missionTimeSec > 90;

    this.addEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${launchPreset}`,
      `CMC ${this.rom.name} initialized in P${progId} (${stepRes.launch.stageName}) at T+${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );

    this.refreshAutoTimeScale();
    return this.getSnapshot();
  }

  public handleCommand(cmd: SimCommand): ObservatorySnapshot {
    switch (cmd.type) {
      case "INIT":
        this.autoTimeScale = true;
        if (cmd.perturbations) {
          this.physics.setPerturbations(cmd.perturbations);
        }
        this.loadPreset(cmd.preset ?? this.preset);
        return this.getSnapshot();

      case "LOAD_STAGE":
        if (cmd.stageId === this.stage.id) {
          this.loadPreset(cmd.preset ?? this.preset);
        }
        return this.getSnapshot();

      case "LOAD_PRESET":
        this.loadPreset(cmd.preset);
        return this.getSnapshot();

      case "SET_PAUSED":
        this.paused = cmd.paused;
        return this.getSnapshot();

      case "SET_TIME_SCALE":
        this.autoTimeScale = false;
        this.timeScale = clamp(cmd.timeScale, 0.1, 16);
        return this.getSnapshot();

      case "SET_AUTO_TIME_SCALE":
        this.autoTimeScale = cmd.enabled;
        this.refreshAutoTimeScale();
        return this.getSnapshot();

      case "STEP_SINGLE_CYCLE":
        return this.stepSingleInstruction();

      case "STEP_FRAME":
        return this.step(cmd.dtSec > 0 ? Math.max(cmd.dtSec, FIXED_TICK_SEC) : 0);

      case "DSKY_KEY":
        this.pressDskyKey(cmd.key, "USER");
        return this.getSnapshot();

      case "SET_OPERATION_MODE":
        this.operationMode = cmd.mode;
        Object.assign(this.computer.switches.input, {
          pitchRateCmd: 0,
          rollRateCmd: 0,
          yawRateCmd: 0,
        });
        this.setControlMode(LAUNCH_CONTROL_MODE_FOR[cmd.mode]);
        return this.getSnapshot();

      case "SET_CONTROL_MODE":
        this.setControlMode(cmd.mode);
        return this.getSnapshot();

      case "SET_MANUAL_INPUT":
        Object.assign(this.computer.switches.input, cmd.input);
        this.computer.pushDiscretes(this.latestStep.state);
        return this.getSnapshot();

      case "SET_PERTURBATIONS":
        this.physics.setPerturbations(cmd.perturbations);
        return this.getSnapshot();

      case "ENGINE_STOP":
        this.computer.switches.input.engineStop = true;
        this.computer.pushDiscretes(this.latestStep.state);
        this.addEvent("PROP", "warn", "ENGINE CUTOFF", "Crew asserted Engine Stop discrete.");
        return this.getSnapshot();

      // Lunar Powered Descent commands are harmless no-ops during Saturn V Launch
      case "INJECT_RR_OVERLOAD":
      case "REDESIGNATE_LPD":
      case "ROD_CLICK":
      case "ENGAGE_P66":
        return this.getSnapshot();
    }
  }

  public stepSingleInstruction(): ObservatorySnapshot {
    const t0 = performance.now();
    const entry = this.computer.stepSingleInstruction();
    this.observe();
    this.perf = {
      stepMs: performance.now() - t0,
      agcCyclesPerStep: entry.mctCost,
      fpsTarget: 60,
    };
    return this.getSnapshot();
  }

  /**
   * Advance by `dtSec` in fixed `FIXED_TICK_SEC` (0.025 s) closed-loop ticks so
   * `1x` and `8x` produce bit-identical launch trajectories and orbital insertions.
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

  /** Diagnostic accessor for the AGC's own onboard launch navigation state. */
  public getAgcNavStateDebug(): ReturnType<LaunchComputerHarness["readLaunchNavigation"]> {
    return this.computer.readLaunchNavigation();
  }

  public getSnapshot(): ObservatorySnapshot {
    const { phase } = this.computer.readProgramState();
    const vehicle = this.latestStep.state;
    const launch = this.latestStep.launch;
    const companionBodies: readonly CompanionBodyState[] = this.latestStep.companionBodies;
    const klumpp = this.computer.readGuidance(vehicle, false);
    const dap = this.computer.readDap();
    const { controlMode, input } = this.computer.switches;

    const autoStick = {
      pitch: clamp(launch.gimbalPitchRad / 0.122, -1, 1),
      roll: clamp(dap.roll.current.angleErrorDeg / 10, -1, 1),
      yaw: clamp(launch.gimbalYawRad / 0.122, -1, 1),
    };

    return {
      stage: this.stage,
      companionBodies,
      launch,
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
      events: [...this.events],
      activeCrewCallout: getActiveLaunchCrewCallout(vehicle.missionTimeSec),
      trajectoryHistoryEnuM: [...this.trajectoryHistoryEnuM],
      predictedTrajectoryEnuM: predictLaunchOrbitalArc(
        vehicle,
        launch,
        this.physics.getPerturbations()
      ),
      perf: { ...this.perf },
    };
  }

  private stepClosedLoopTick(dtSec: number): number {
    // 1. Read Saturn V actuators strictly from AGC output channels & step 6-DOF physics
    const result = this.physics.step(dtSec, this.computer.readActuators());
    this.latestStep = result;

    // 2. Push PIPA pulses, 72 deg REFSMMAT CDU angles & discrete switches strictly to AGC hardware
    this.computer.pushSensors(result.state, result.pipaDeltaPulses, result.launch);

    // 3. Advance Block II AGC CPU by exact matching MCTs with fractional carry
    this.mctResidual += dtSec / AGC_MCT_SEC;
    const { mctsAdvanced } = this.computer.advanceMcts(Math.floor(this.mctResidual));
    this.mctResidual -= mctsAdvanced;

    this.observe();
    this.computer.recordTelemetry(mctsAdvanced);
    this.recordTrajectoryPoint(result.state);
    return mctsAdvanced;
  }

  private pressDskyKey(key: DskyKey, by: CrewKeypress["by"]): void {
    this.computer.pressDskyKey(key);
    this.keypressSeq += 1;
    this.lastKeypress = {
      seq: this.keypressSeq,
      key,
      missionTimeSec: this.latestStep.state.missionTimeSec,
      by,
    };
    this.observe();
    this.addEvent("DSKY", "info", `DSKY Key: ${key}`, `Crew pressed ${key} on CMC DSKY keypad.`);
  }

  private setControlMode(mode: ControlMode): void {
    this.computer.switches.controlMode = mode;
    this.computer.pushDiscretes(this.latestStep.state);
    this.addEvent(
      "PHASE",
      "info",
      `Control Mode: ${mode}`,
      `Switched Saturn V control authority to ${mode}.`
    );
  }

  private observe(): void {
    const program = this.computer.syncDisplayAlarms();
    const v = this.latestStep.state;
    const l = this.latestStep.launch;

    if (l.holdDownReleased && !this.prevHoldDownReleased) {
      this.addEvent(
        "STAGE",
        "success",
        "LIFTOFF — LC-39A",
        "5x F-1 mainstage thrust confirmed; hold-down arms released."
      );
      this.prevHoldDownReleased = true;
    }

    if (l.towerCleared && !this.prevTowerCleared) {
      this.addEvent(
        "STAGE",
        "info",
        "TOWER CLEARED",
        `Saturn V cleared 120 m LUT at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevTowerCleared = true;
    }

    if (
      !this.maxQLogged &&
      l.aero.maxQPa > 20_000 &&
      l.aero.dynamicPressurePa < l.aero.maxQPa * 0.96
    ) {
      this.maxQLogged = true;
      this.addEvent(
        "PHASE",
        "info",
        "MAX-Q PASSED",
        `Peak dynamic pressure ${(l.aero.maxQPa / 1000).toFixed(1)} kPa at Mach ${l.aero.machNumber.toFixed(2)}.`
      );
    }

    if (l.centerEngineCutoff && !this.prevCenterCutoff) {
      const label = l.activeStage === 1 ? "S-IC IECO" : "S-II CECO";
      this.addEvent(
        "PROP",
        "info",
        label,
        `Inboard center engine cut off at T+${v.missionTimeSec.toFixed(1)} s (4 outboard engines active).`
      );
    }
    this.prevCenterCutoff = l.centerEngineCutoff;

    if (!l.interstageAttached && this.prevInterstageAttached) {
      this.addEvent(
        "STAGE",
        "info",
        "INTERSTAGE JETTISON",
        `S-IC/S-II interstage skirt separated at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevInterstageAttached = false;
    }

    if (!l.lesAttached && this.prevLesAttached) {
      this.addEvent(
        "STAGE",
        "info",
        "LES TOWER JETTISON",
        `Launch Escape System tower jettisoned at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevLesAttached = false;
    }

    if (l.activeStage !== this.prevStage) {
      if (l.activeStage === 2) {
        this.addEvent(
          "STAGE",
          "success",
          "S-IC / S-II STAGING",
          `S-IC separated at alt ${(v.altitudeM / 1000).toFixed(1)} km; 5x J-2 S-II ignition.`
        );
      } else if (l.activeStage === 3) {
        this.addEvent(
          "STAGE",
          "success",
          "S-II / S-IVB STAGING",
          `S-II separated at alt ${(v.altitudeM / 1000).toFixed(1)} km; single J-2 S-IVB ignition.`
        );
      } else if (l.activeStage === 4) {
        this.addEvent(
          "STAGE",
          "success",
          "SECO-1 — EARTH PARKING ORBIT",
          `S-IVB cutoff at T+${v.missionTimeSec.toFixed(1)} s, alt ${(v.altitudeM / 1000).toFixed(1)} km, ${Math.round(l.stagePropellantKg)} kg TLI propellant remaining.`
        );
      }
      this.prevStage = l.activeStage;
    }

    if (program.phase !== this.prevPhase) {
      this.prevPhase = program.phase;
    }
  }

  private recordTrajectoryPoint(vehicle: VehicleState6Dof): void {
    const last = this.trajectoryHistoryEnuM[this.trajectoryHistoryEnuM.length - 1];
    const alt = getEarthAltitudeM(vehicle.positionEnuM);
    const minSpacingM = alt < 2_000 ? 50 : alt < 50_000 ? 1_000 : 12_000;
    if (!last || vecDistance(last, vehicle.positionEnuM) >= minSpacingM) {
      this.trajectoryHistoryEnuM.push(vehicle.positionEnuM);
      if (this.trajectoryHistoryEnuM.length > MAX_HISTORY_POINTS) {
        const compacted: Vec3[] = [];
        for (let i = 0; i < this.trajectoryHistoryEnuM.length; i += 2) {
          compacted.push(this.trajectoryHistoryEnuM[i]);
        }
        compacted.push(vehicle.positionEnuM);
        this.trajectoryHistoryEnuM = compacted;
      }
    }
  }

  private addEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    this.eventSeq += 1;
    this.events.push({
      id: `launch-evt-${this.eventSeq}`,
      missionTimeSec: this.latestStep.state.missionTimeSec,
      kind,
      severity,
      title,
      detail,
    });
    if (this.events.length > MAX_MISSION_EVENTS) {
      this.events.shift();
    }
  }

  private refreshAutoTimeScale(): void {
    if (!this.autoTimeScale) return;
    const { phase, alarmCode } = this.computer.readProgramState();
    this.timeScale = computeLaunchAutoTimeScale(
      this.latestStep.state,
      this.latestStep.launch,
      phase,
      alarmCode
    );
  }
}
