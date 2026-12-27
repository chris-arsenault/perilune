/**
 * Closed-loop Apollo 11 Saturn V (SA-506) Launch to Earth Parking Orbit simulation.
 *
 * Extends `BaseStageSimulation` for deterministic 40 Hz (`0.025 s`) stepping, fractional
 * MCT advancement, and common command dispatch; orchestrates:
 * - `SaturnVPhysicsEngine` (6-DOF rigid-body Earth ascent, US-76 atmosphere, transonic aero,
 *   3-stage ambient-pressure propulsion, ballistic companion spent stages, PIPA/CDU sensors)
 * - `SaturnVLvdc` (IBM Saturn V Launch Vehicle Digital Computer & ST-124M inertial platform
 *   providing primary ascent guidance, staging, and TVC steering in `AUTO` / `LVDC_PRIMARY`)
 * - `LaunchComputerHarness` (Block II `AgcCpu` executing clean-room `COLOSSUS-249-PERILUNE`
 *   Program `P11` Monitor + Backup TVC DAP strictly across hardware I/O channels on every tick,
 *   assuming primary steering in `MANUAL` / `CMC_BACKUP`)
 * - `AutomatedCrew` (scripted Apollo 11 crew typing `V16 N62 E` / `V06 N62 E` DSKY procedures)
 * - `FlightRecorder` (bounded mission event ring buffer + altitude-adaptive ascent trail)
 * - `getActiveLaunchCrewCallout` (authentic Apollo 11 SA-506 air-to-ground voice tape)
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { AgcCpu } from "../agc";
import {
  DEFAULT_PERTURBATIONS,
  EARTH_RADIUS,
  LAUNCH_TLI_STAGE,
  SATURN_V_STAGES,
  type AgcRomImage,
  type CompanionBodyState,
  type GuidancePhase,
  type LaunchScenarioPreset,
  type LaunchVehicleTelemetry,
  type LvdcAuthority,
  type MissionEvent,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type SaturnVStageIndex,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  AutomatedCrew,
  dapEquivalentStick,
  getActiveLaunchCrewCallout,
  gimbalEquivalentStick,
  LAUNCH_PROCEDURES,
} from "../crew";
import { LVDC_ROLL_TORQUE_FULL_SCALE_NM, SaturnVLvdc, type LvdcLaunchSensors } from "../lvdc";
import {
  clamp,
  computeEarthGravityEnu,
  getEarthAltitudeM,
  quatRotateVec,
  rk4CombineVec3,
  SaturnVPhysicsEngine,
  vecAddScaled,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
} from "../physics";
import { BaseStageSimulation, type StageComputerHandle } from "./baseSimulation";
import { FlightRecorder } from "./flightRecorder";
import { LaunchComputerHarness } from "./launchComputerHarness";
import { computeLaunchAutoTimeScale } from "./timeWarp";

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
  let pos: Vec3 = vehicle.positionEnuM;
  let vel: Vec3 = vehicle.velocityEnuMps;

  if (!launch.holdDownReleased) {
    return points;
  }

  const poweredBoost =
    launch.activeStage < 4 &&
    launch.enginesActive > 0 &&
    launch.engineThrustN > 1_000 &&
    vehicle.mass.totalMassKg > 1_000;

  if (!poweredBoost && Math.hypot(vel[0], vel[1], vel[2]) < 10) {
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
    const a1 = evalAccel(pos, vel, t0);

    const p2 = vecAddScaled(pos, vel, halfH);
    const v2 = vecAddScaled(vel, a1, halfH);
    const a2 = evalAccel(p2, v2, t0 + halfH);

    const p3 = vecAddScaled(pos, v2, halfH);
    const v3 = vecAddScaled(vel, a2, halfH);
    const a3 = evalAccel(p3, v3, t0 + halfH);

    const p4 = vecAddScaled(pos, v3, h);
    const v4 = vecAddScaled(vel, a3, h);
    const a4 = evalAccel(p4, v4, t0 + h);

    pos = rk4CombineVec3(pos, vel, v2, v3, v4, h);
    vel = rk4CombineVec3(vel, a1, a2, a3, a4, h);

    const r = Math.hypot(pos[0], pos[1], pos[2] + EARTH_RADIUS);
    if (r < EARTH_RADIUS) {
      const scale = EARTH_RADIUS / Math.max(1, r);
      points.push([pos[0] * scale, pos[1] * scale, (pos[2] + EARTH_RADIUS) * scale - EARTH_RADIUS]);
      break;
    }
    points.push(pos);
  }
  return points;
}

export class LaunchSimulation extends BaseStageSimulation {
  public readonly stage: MissionStageDescriptor = LAUNCH_TLI_STAGE;
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly physics: SaturnVPhysicsEngine;
  public readonly terrainMeta: TerrainPatchMeta | null = null;

  private readonly computer: LaunchComputerHarness;
  private readonly lvdc = new SaturnVLvdc();
  private readonly crew = new AutomatedCrew(LAUNCH_PROCEDURES);
  private readonly recorder = new FlightRecorder({
    idPrefix: "launch-evt",
    maxEvents: 80,
    maxHistoryPoints: 400,
    minSpacingFn: (posEnuM) => {
      const alt = getEarthAltitudeM(posEnuM);
      return alt < 2_000 ? 50 : alt < 50_000 ? 1_000 : 12_000;
    },
  });

  private preset: LaunchScenarioPreset = "LAUNCH_FULL";
  private latestStep!: SaturnVStepResult;

  // Stage transition observers
  private prevStage: SaturnVStageIndex = 1;
  private prevPhase: GuidancePhase = "S1C_BOOST";
  private prevHoldDownReleased = false;
  private prevTowerCleared = false;
  private prevCenterCutoff = false;
  private prevInterstageAttached = true;
  private prevLesAttached = true;
  private maxQLogged = false;

  constructor(
    preset: SimScenarioPreset = "LAUNCH_FULL",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    super();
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
    this.computer.resetSwitches(this.stage.defaultControlMode[this.operationMode]);
    this.resetTickAccumulators();

    const stepRes = this.physics.loadPreset(launchPreset);
    this.latestStep = stepRes;

    this.lvdc.resetForLaunch(
      launchPreset,
      stepRes.state.positionEnuM,
      stepRes.state.velocityEnuMps,
      stepRes.launch.activeStage
    );
    this.crew.takeOver(stepRes.state.missionTimeSec);

    const { progId, phase } = this.computer.resetWithUplink(
      launchPreset,
      stepRes.state,
      [0, 0, 0],
      stepRes.launch
    );

    this.recorder.reset(stepRes.state.positionEnuM);
    this.prevStage = stepRes.launch.activeStage;
    this.prevPhase = phase;
    this.prevHoldDownReleased = stepRes.launch.holdDownReleased;
    this.prevTowerCleared = stepRes.launch.towerCleared;
    this.prevCenterCutoff = stepRes.launch.centerEngineCutoff;
    this.prevInterstageAttached = stepRes.launch.interstageAttached;
    this.prevLesAttached = stepRes.launch.lesAttached;
    this.maxQLogged = stepRes.state.missionTimeSec > 90;

    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${launchPreset}`,
      `CMC ${this.rom.name} initialized in P${progId} (${stepRes.launch.stageName}) at T+${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );

    this.refreshAutoTimeScale();
    return this.getSnapshot();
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
    const klumpp = this.computer.readGuidance(vehicle);
    const dap = this.computer.readDap();
    const { controlMode, input } = this.computer.switches;
    const authority = this.getLvdcAuthority();

    const gimbalMaxRad =
      launch.activeStage <= 3 ? SATURN_V_STAGES[launch.activeStage - 1].gimbalMaxRad : 0;
    const autoStick =
      gimbalMaxRad > 0
        ? gimbalEquivalentStick(launch.gimbalPitchRad, launch.gimbalYawRad, gimbalMaxRad, dap.roll)
        : dapEquivalentStick(dap);

    return {
      stage: this.stage,
      companionBodies,
      launch,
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
      activeCrewCallout: getActiveLaunchCrewCallout(vehicle.missionTimeSec),
      trajectoryHistoryEnuM: this.recorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: predictLaunchOrbitalArc(
        vehicle,
        launch,
        this.physics.getPerturbations()
      ),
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
      this.recordEvent(
        "PHASE",
        "info",
        "LVDC PRIMARY AUTHORITY",
        "LV Guidance switch set to IBM Saturn V LVDC primary ascent steering."
      );
    } else {
      this.recordEvent(
        "PHASE",
        "warn",
        "CMC BACKUP AUTHORITY",
        "LV Guidance switch set to Block II AGC (CMC) manual backup steering."
      );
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

    // 2. IBM LVDC + ST-124M runs on every tick strictly from sensed inertial & stage discretes
    const authority = this.getLvdcAuthority();
    const curState = this.latestStep.state;
    const curLaunch = this.latestStep.launch;
    const lvdcSensors: LvdcLaunchSensors = {
      missionTimeSec: curState.missionTimeSec,
      activeStage: curLaunch.activeStage,
      stagePropellantKg: curLaunch.stagePropellantKg,
      stagePropellantPct: curLaunch.stagePropellantPct,
      attitude: curState.attitude,
      angularVelocityBodyRadPerSec: curState.angularVelocityBodyRadPerSec,
      sensedSpecificForceBodyMps2: curState.imu.sensedAccelBodyMps2,
      holdDownReleased: curLaunch.holdDownReleased,
      interstageAttached: curLaunch.interstageAttached,
      lesAttached: curLaunch.lesAttached,
      centerEngineCutoff: curLaunch.centerEngineCutoff,
      engineStopDiscrete: this.computer.switches.input.engineStop,
    };
    const lvdcCmd = this.lvdc.stepLaunch(dtSec, lvdcSensors, authority);
    const lvdcSnap = this.lvdc.getSnapshot(authority);

    // 3. Authentic Apollo 11 "LV Guidance" actuator mux: LVDC primary (AUTO) vs CMC backup (MANUAL)
    const agcActuator = this.computer.readActuators();
    const actuatorCmd: SaturnVActuatorCommand =
      authority === "LVDC_PRIMARY"
        ? {
            enginesIgnited: lvdcCmd.ignited,
            throttleCmd: lvdcCmd.throttleCmd,
            centerEngineCutoff: lvdcCmd.centerEngineCutoff,
            commandedStage: lvdcSnap.activeStage,
            jettisonInterstage: lvdcCmd.jettisonInterstage,
            jettisonLes: lvdcCmd.jettisonLes,
            gimbalPitchRad: lvdcCmd.gimbalPitchRad,
            gimbalYawRad: lvdcCmd.gimbalYawRad,
            rollTorqueCmd: clamp(
              lvdcCmd.rcsTorqueCmdBodyNm[2] / LVDC_ROLL_TORQUE_FULL_SCALE_NM,
              -1,
              1
            ),
          }
        : agcActuator;

    // 4. Step 6-DOF Saturn V physics
    const result = this.physics.step(dtSec, actuatorCmd);
    this.latestStep = result;

    // 5. Block II AGC (CMC) runs on every tick strictly across hardware counters & channels
    this.computer.pushSensors(result.state, result.pipaDeltaPulses, result.launch);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);

    this.observe();
    this.computer.recordTelemetry(mctsAdvanced);
    this.recorder.recordPosition(result.state.positionEnuM);
    return mctsAdvanced;
  }

  private getLvdcAuthority(): LvdcAuthority {
    return this.operationMode === "AUTO" ? "LVDC_PRIMARY" : "CMC_BACKUP";
  }

  protected observe(): void {
    const program = this.computer.syncDisplayAlarms();
    const v = this.latestStep.state;
    const l = this.latestStep.launch;

    if (l.holdDownReleased && !this.prevHoldDownReleased) {
      this.recordEvent(
        "STAGE",
        "success",
        "LIFTOFF — LC-39A",
        "5x F-1 mainstage thrust confirmed; hold-down arms released."
      );
      this.prevHoldDownReleased = true;
    }

    if (l.towerCleared && !this.prevTowerCleared) {
      this.recordEvent(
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
      this.recordEvent(
        "PHASE",
        "info",
        "MAX-Q PASSED",
        `Peak dynamic pressure ${(l.aero.maxQPa / 1000).toFixed(1)} kPa at Mach ${l.aero.machNumber.toFixed(2)}.`
      );
    }

    if (l.centerEngineCutoff && !this.prevCenterCutoff) {
      const label = l.activeStage === 1 ? "S-IC IECO" : "S-II CECO";
      this.recordEvent(
        "PROP",
        "info",
        label,
        `Inboard center engine cut off at T+${v.missionTimeSec.toFixed(1)} s (4 outboard engines active).`
      );
    }
    this.prevCenterCutoff = l.centerEngineCutoff;

    if (!l.interstageAttached && this.prevInterstageAttached) {
      this.recordEvent(
        "STAGE",
        "info",
        "INTERSTAGE JETTISON",
        `S-IC/S-II interstage skirt separated at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevInterstageAttached = false;
    }

    if (!l.lesAttached && this.prevLesAttached) {
      this.recordEvent(
        "STAGE",
        "info",
        "LES TOWER JETTISON",
        `Launch Escape System tower jettisoned at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevLesAttached = false;
    }

    if (l.activeStage !== this.prevStage) {
      if (l.activeStage === 2) {
        this.recordEvent(
          "STAGE",
          "success",
          "S-IC / S-II STAGING",
          `S-IC separated at alt ${(v.altitudeM / 1000).toFixed(1)} km; 5x J-2 S-II ignition.`
        );
      } else if (l.activeStage === 3) {
        this.recordEvent(
          "STAGE",
          "success",
          "S-II / S-IVB STAGING",
          `S-II separated at alt ${(v.altitudeM / 1000).toFixed(1)} km; single J-2 S-IVB ignition.`
        );
      } else if (l.activeStage === 4) {
        this.recordEvent(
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

  protected refreshAutoTimeScale(): void {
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
