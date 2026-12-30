/**
 * Physical Saturn V launch vehicle (S-IC, S-II, S-IVB + IBM LVDC / ST-124M Instrument Unit).
 *
 * Wraps `SaturnVPhysicsEngine` and `InstrumentUnit` untouched so launch ascent trajectories,
 * staging events, and S-IVB orbital guidance remain bit-identical.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  EARTH_RADIUS,
  LAUNCH_COUNTDOWN_SEC,
  STANDARD_G0,
  type ControlMode,
  type FullVehiclePropellantTree,
  type LaunchScenarioPreset,
  type LaunchVehicleTelemetry,
  type LvdcAuthority,
  type LvdcSnapshot,
  type MutableFullVehiclePropellantTree,
  type OperationMode,
  type PerturbationConfig,
  type Quat,
  type SaturnVStageIndex,
  type Vec3,
  type VehicleState6Dof,
} from "../../contracts";
import {
  LVDC_ROLL_TORQUE_FULL_SCALE_NM,
  type LvdcCheckpoint,
  type LvdcInjectionTarget,
  type LvdcOrbitCommand,
} from "../../lvdc";
import {
  SaturnVPhysicsEngine,
  clamp,
  computeEarthGravityEnu,
  convertLaunchStateToCislunarInitial,
  createInitialFullPropellantTree,
  createSaturnVPresetInitialCondition,
  quatRotateVec,
  rk4CombineVec3,
  vecAddScaled,
  vecNormalize,
  type CislunarInitialCondition,
  type CislunarStepResult,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
} from "../../physics";
import type { RecordEventFn } from "../groundLink";
import { InstrumentUnit } from "../instrumentUnit";
import type { LaunchComputerHarness } from "../launchComputerHarness";

/** Settling duration in EARTH_ORBIT after SECO-1 before exact Handoff 1 into ECI EPO coast (s). */
const EPO_HANDOFF_SETTLE_SEC = 15.0;

const PREDICTED_LAUNCH_ARC_POINTS = 64;

/** Predict the short-horizon Saturn V orbital/ballistic arc in `EARTH_KSC_ENU`. */
export function predictLaunchOrbitalArc(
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
  const h = horizonSec / PREDICTED_LAUNCH_ARC_POINTS;
  const halfH = 0.5 * h;

  const bodyZEnu = quatRotateVec(vehicle.attitude, [0, 0, 1]);
  const thrustDir0 = vecNormalize(bodyZEnu, [0, 0, 1]);
  const m0 = Math.max(1_000, vehicle.mass.totalMassKg);
  const dryFloor = Math.max(1_000, m0 - Math.max(0, launch.stagePropellantKg));
  const mdot =
    poweredBoost && launch.engineIspSec > 10
      ? launch.engineThrustN / (launch.engineIspSec * STANDARD_G0)
      : 0;

  const evalAccel = (p: Vec3, v: Vec3, tElapsed: number): Vec3 => {
    const g = computeEarthGravityEnu(p, v, perturbations);
    if (!poweredBoost) return g;
    const mNow = Math.max(dryFloor, m0 - mdot * tElapsed);
    if (mNow <= dryFloor + 1) return g;
    const aThrust = launch.engineThrustN / mNow;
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

  for (let i = 0; i < PREDICTED_LAUNCH_ARC_POINTS; i++) {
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

export interface SaturnVLaunchTickOptions {
  readonly dtSec: number;
  readonly operationMode: OperationMode;
  readonly launchCmc: LaunchComputerHarness;
  readonly propTree: MutableFullVehiclePropellantTree;
  readonly advanceAgcTick: (dtSec: number) => number;
  readonly stepLaunchCrew: (missionTimeSec: number, progLampLit: boolean) => void;
  readonly recordEvent: RecordEventFn;
  readonly recordPosition: (posEnuM: Vec3) => void;
  readonly onParkingOrbitTick: (orbit: CislunarInitialCondition, totalMassKg: number) => void;
  readonly onHandoff1Ready: () => void;
}

/**
 * Physical Saturn V launch vehicle (S-IC, S-II, S-IVB + IBM LVDC Instrument Unit).
 */
export class SaturnV {
  public readonly physics: SaturnVPhysicsEngine;
  public readonly lvdc = new InstrumentUnit();
  public stepResult!: SaturnVStepResult;

  public s1cPropKg: number;
  public s2PropKg: number;
  public s4bPropKg: number;

  private perturbations: PerturbationConfig;
  private epoSettleElapsedSec = 0;

  // Launch event observers
  private prevLaunchStage: SaturnVStageIndex = 1;
  private prevHoldDownReleased = false;
  private prevTowerCleared = false;
  private prevCenterCutoff = false;
  private prevInterstageAttached = true;
  private prevLesAttached = true;
  private maxQLogged = false;

  constructor(perturbations: PerturbationConfig) {
    this.perturbations = { ...perturbations };
    this.physics = new SaturnVPhysicsEngine("LAUNCH_FULL", this.perturbations);
    const initialProp = createInitialFullPropellantTree();
    this.s1cPropKg = initialProp.s1cPropKg;
    this.s2PropKg = initialProp.s2PropKg;
    this.s4bPropKg = initialProp.s4bPropKg;
  }

  public setPerturbations(perturbations: PerturbationConfig): void {
    this.perturbations = { ...perturbations };
    this.physics.setPerturbations(this.perturbations);
  }

  /** Predicted Saturn V trajectory arc in `EARTH_KSC_ENU`. */
  public get predictedArc(): Vec3[] {
    return predictLaunchOrbitalArc(
      this.stepResult.state,
      this.stepResult.launch,
      this.perturbations
    );
  }

  /** Injection time the LVDC is waiting for or flying, or `null` with no target aboard. */
  public get injectionTimeSec(): number | null {
    return this.lvdc.getSnapshot().injectionTimeSec;
  }

  public getLvdcSnapshot(authority?: LvdcAuthority): LvdcSnapshot {
    return this.lvdc.getSnapshot(authority);
  }

  public uplinkInjection(target: LvdcInjectionTarget): boolean {
    return this.lvdc.uplinkInjection(target);
  }

  public loadOrbitCheckpoint(attitudeEci: Quat, checkpoint: LvdcCheckpoint): void {
    this.lvdc.loadOrbitCheckpoint(attitudeEci, checkpoint);
  }

  public stepOrbitGuidance(
    dtSec: number,
    cislunarStep: CislunarStepResult,
    engineStopDiscrete: boolean,
    authority: LvdcAuthority
  ): { readonly command: LvdcOrbitCommand; readonly snapshot: LvdcSnapshot } {
    const command = this.lvdc.stepOrbit(dtSec, cislunarStep, engineStopDiscrete, authority);
    const snapshot = this.lvdc.getSnapshot(authority);
    return { command, snapshot };
  }

  public senseOrbit(dtSec: number, vehicle: VehicleState6Dof): void {
    this.lvdc.senseOrbit(dtSec, vehicle);
  }

  public getLaunchAuthority(operationMode: OperationMode): LvdcAuthority {
    return operationMode === "AUTO" ? "LVDC_PRIMARY" : "CMC_BACKUP";
  }

  /** Reset Saturn V physics, LVDC, propellant tree, and observers for a launch preset. */
  public resetForPreset(opts: {
    readonly launchPreset: LaunchScenarioPreset;
    readonly isFullMission: boolean;
    readonly launchCmc: LaunchComputerHarness;
    readonly controlMode: ControlMode;
    readonly propTree: MutableFullVehiclePropellantTree;
  }): { readonly stepResult: SaturnVStepResult; readonly progId: number } {
    const { launchPreset, isFullMission, launchCmc, controlMode, propTree } = opts;

    launchCmc.resetSwitches(controlMode);
    const stepRes = isFullMission
      ? this.physics.resetFromInitialCondition({
          ...createSaturnVPresetInitialCondition(launchPreset),
          missionTimeSec: -LAUNCH_COUNTDOWN_SEC,
          getSec: -LAUNCH_COUNTDOWN_SEC,
        })
      : this.physics.loadPreset(launchPreset);
    this.stepResult = stepRes;
    this.epoSettleElapsedSec = 0;

    // Synchronize initial propellant tree to the loaded launch preset stage
    this.syncStagePropellants(stepRes.launch, propTree);

    if (launchPreset === "LAUNCH_FULL") {
      this.lvdc.prepareForLaunch(stepRes.state);
    } else {
      this.lvdc.loadLaunchCheckpoint(stepRes.state, stepRes.launch.activeStage);
    }

    const { progId } =
      launchPreset === "LAUNCH_FULL"
        ? launchCmc.powerUpOnPad(stepRes.state, stepRes.launch)
        : launchCmc.loadCheckpoint(stepRes.state, stepRes.launch);

    this.prevLaunchStage = stepRes.launch.activeStage;
    this.prevHoldDownReleased = stepRes.launch.holdDownReleased;
    this.prevTowerCleared = stepRes.launch.towerCleared;
    this.prevCenterCutoff = stepRes.launch.centerEngineCutoff;
    this.prevInterstageAttached = stepRes.launch.interstageAttached;
    this.prevLesAttached = stepRes.launch.lesAttached;
    this.maxQLogged = stepRes.state.missionTimeSec > 90;

    return { stepResult: stepRes, progId };
  }

  /** Execute one exact 40 Hz Launch closed-loop tick with `LaunchComputerHarness` + `InstrumentUnit`. */
  public stepLaunchTick(opts: SaturnVLaunchTickOptions): number {
    const { dtSec, operationMode, launchCmc, propTree } = opts;

    // The ground sequencer holds the launch vehicle, still clamped down, until T+0. Columbia's
    // computer is already running, its clock counting up to zero.
    if (this.stepResult.state.missionTimeSec < -1e-9) {
      const waiting = this.physics.step(dtSec);
      this.stepResult = waiting;
      launchCmc.pushSensors(waiting.state, waiting.pipaDeltaPulses, waiting.launch);
      return opts.advanceAgcTick(dtSec);
    }

    if (operationMode === "AUTO") {
      opts.stepLaunchCrew(this.stepResult.state.missionTimeSec, launchCmc.isProgLampLit());
    }

    const authority = this.getLaunchAuthority(operationMode);
    const lvdcCmd = this.lvdc.stepLaunch(
      dtSec,
      this.stepResult.state.missionTimeSec,
      this.stepResult.launch,
      launchCmc.switches.input.engineStop,
      authority
    );
    const lvdcSnap = this.lvdc.getSnapshot(authority);

    const agcActuator = launchCmc.readActuators();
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

    const result = this.physics.step(dtSec, actuatorCmd);
    this.stepResult = result;
    this.lvdc.senseLaunch(dtSec, result.state);

    // Continuously update full vehicle propellant tree from actual burned stages
    this.syncStagePropellants(result.launch, propTree);

    launchCmc.pushSensors(result.state, result.pipaDeltaPulses, result.launch);
    const mctsAdvanced = opts.advanceAgcTick(dtSec);

    this.observeLaunchEvents(launchCmc, opts.recordEvent);
    launchCmc.recordTelemetry(mctsAdvanced);
    opts.recordPosition(result.state.positionEnuM);

    // After SECO-1 settles briefly in Earth Parking Orbit, perform exact zero-reset Handoff 1
    if (result.launch.activeStage === 4) {
      this.epoSettleElapsedSec += dtSec;
      const orbit = this.computeHandoff1InitialState(propTree);
      opts.onParkingOrbitTick(orbit, result.state.mass.totalMassKg);
      if (this.epoSettleElapsedSec >= EPO_HANDOFF_SETTLE_SEC - 1e-9) {
        opts.onHandoff1Ready();
      }
    }

    return mctsAdvanced;
  }

  /** Report liftoff, tower clear, Max-Q, engine cutoffs, jettisons, staging, and SECO-1. */
  public observeLaunchEvents(launchCmc: LaunchComputerHarness, recordEvent: RecordEventFn): void {
    launchCmc.syncDisplayAlarms();
    const v = this.stepResult.state;
    const l = this.stepResult.launch;

    if (l.holdDownReleased && !this.prevHoldDownReleased) {
      recordEvent(
        "STAGE",
        "success",
        "LIFTOFF — LC-39A",
        "5x F-1 mainstage thrust confirmed; hold-down arms released."
      );
      this.prevHoldDownReleased = true;
    }
    if (l.towerCleared && !this.prevTowerCleared) {
      recordEvent(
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
      recordEvent(
        "PHASE",
        "info",
        "MAX-Q PASSED",
        `Peak dynamic pressure ${(l.aero.maxQPa / 1000).toFixed(1)} kPa at Mach ${l.aero.machNumber.toFixed(2)}.`
      );
    }
    if (l.centerEngineCutoff && !this.prevCenterCutoff) {
      const label = l.activeStage === 1 ? "S-IC IECO" : "S-II CECO";
      recordEvent(
        "PROP",
        "info",
        label,
        `Inboard center engine cut off at T+${v.missionTimeSec.toFixed(1)} s (4 outboard engines active).`
      );
    }
    this.prevCenterCutoff = l.centerEngineCutoff;

    if (!l.interstageAttached && this.prevInterstageAttached) {
      recordEvent(
        "STAGE",
        "info",
        "INTERSTAGE JETTISON",
        `S-IC/S-II interstage skirt separated at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevInterstageAttached = false;
    }
    if (!l.lesAttached && this.prevLesAttached) {
      recordEvent(
        "STAGE",
        "info",
        "LES TOWER JETTISON",
        `Launch Escape System tower jettisoned at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevLesAttached = false;
    }
    if (l.activeStage !== this.prevLaunchStage) {
      if (l.activeStage === 2) {
        recordEvent(
          "STAGE",
          "success",
          "S-IC / S-II STAGING",
          `S-IC separated at alt ${(v.altitudeM / 1000).toFixed(1)} km; 5x J-2 S-II ignition.`
        );
      } else if (l.activeStage === 3) {
        recordEvent(
          "STAGE",
          "success",
          "S-II / S-IVB STAGING",
          `S-II separated at alt ${(v.altitudeM / 1000).toFixed(1)} km; single J-2 S-IVB ignition.`
        );
      } else if (l.activeStage === 4) {
        recordEvent(
          "STAGE",
          "success",
          "SECO-1 — EARTH PARKING ORBIT",
          `S-IVB cutoff at T+${v.missionTimeSec.toFixed(1)} s, alt ${(v.altitudeM / 1000).toFixed(1)} km, ${Math.round(l.stagePropellantKg)} kg TLI propellant remaining.`
        );
      }
      this.prevLaunchStage = l.activeStage;
    }
  }

  /** Compute exact zero-reset `EARTH_KSC_ENU -> EARTH_INERTIAL` handoff state for Leg 2. */
  public computeHandoff1InitialState(
    propTree: FullVehiclePropellantTree
  ): CislunarInitialCondition {
    return convertLaunchStateToCislunarInitial(
      this.stepResult.state,
      this.stepResult.launch,
      propTree
    );
  }

  private syncStagePropellants(
    launch: LaunchVehicleTelemetry,
    propTree: MutableFullVehiclePropellantTree
  ): void {
    if (launch.activeStage === 1) {
      propTree.s1cPropKg = launch.stagePropellantKg;
    } else if (launch.activeStage === 2) {
      propTree.s1cPropKg = 0;
      propTree.s2PropKg = launch.stagePropellantKg;
    } else {
      propTree.s1cPropKg = 0;
      propTree.s2PropKg = 0;
      propTree.s4bPropKg = launch.stagePropellantKg;
    }
    this.s1cPropKg = propTree.s1cPropKg;
    this.s2PropKg = propTree.s2PropKg;
    this.s4bPropKg = propTree.s4bPropKg;
  }
}
