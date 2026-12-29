/**
 * The Saturn V instrument unit: the ST-124M platform and the LVDC that reads it.
 *
 * The simulator feeds the vehicle's motion to the platform here. The LVDC gets the platform's
 * readings, stage discretes and the uplinked injection command, and nothing else.
 */

import {
  EARTH_OMEGA,
  type LaunchTargets,
  type LaunchVehicleTelemetry,
  type LvdcAuthority,
  type LvdcSnapshot,
  type Mat3,
  type Quat,
  type VehicleState6Dof,
} from "../contracts";
import {
  SaturnVLvdc,
  type LvdcCheckpoint,
  type LvdcInjectionTarget,
  type LvdcLaunchCommand,
  type LvdcOrbitCommand,
} from "../lvdc";
import { launchTargets } from "../mission-control";
import {
  kscEnuToEci,
  quatInvRotateVec,
  st124mAxes,
  St124mPlatform,
  vecAdd,
  type CislunarStepResult,
} from "../physics";

/** A launch state on inertial axes. */
export function launchStateEci(v: VehicleState6Dof) {
  return kscEnuToEci(v.positionEnuM, v.velocityEnuMps, v.attitude, v.missionTimeSec);
}

/** The command module platform's launch alignment (REF -> ECI): downrange, port, up at the pad. */
export function launchPlatform(): Mat3 {
  const [up, right, down] = st124mAxes(launchTargets());
  return [down[0], -right[0], up[0], down[1], -right[1], up[1], down[2], -right[2], up[2]];
}

export class InstrumentUnit {
  readonly #targets: LaunchTargets = launchTargets();
  readonly #platform = new St124mPlatform(this.#targets);
  readonly #lvdc = new SaturnVLvdc(this.#targets);

  /** Ready on the pad: launch data loaded, platform aligned, navigation at the pad. */
  public prepareForLaunch(vehicle: VehicleState6Dof): void {
    this.#platform.align(this.#targets, launchStateEci(vehicle).attitudeEci);
    this.#lvdc.resetForLaunch(this.#targets);
  }

  /** Jump-in checkpoint during ascent. A flight from the pad never calls this. */
  public loadLaunchCheckpoint(vehicle: VehicleState6Dof, stage: LvdcCheckpoint["stage"]): void {
    const { positionEciM, velocityEciMps, attitudeEci } = launchStateEci(vehicle);
    const { missionTimeSec } = vehicle;
    this.#platform.align(this.#targets, attitudeEci);
    this.#lvdc.loadCheckpoint(this.#targets, {
      missionTimeSec,
      stage,
      positionEciM,
      velocityEciMps,
    });
  }

  /** Jump-in checkpoint from parking orbit on. A flight from the pad never calls this. */
  public loadOrbitCheckpoint(attitudeEci: Quat, checkpoint: LvdcCheckpoint): void {
    this.#platform.align(this.#targets, attitudeEci);
    this.#lvdc.loadCheckpoint(this.#targets, checkpoint);
  }

  /** Move the platform with the vehicle over a launch step. */
  public senseLaunch(dtSec: number, vehicle: VehicleState6Dof): void {
    const { attitudeEci } = launchStateEci(vehicle);
    const spin = quatInvRotateVec(attitudeEci, [0, 0, EARTH_OMEGA]);
    this.#platform.sense(
      dtSec,
      attitudeEci,
      vecAdd(vehicle.angularVelocityBodyRadPerSec, spin),
      vehicle.imu.sensedAccelBodyMps2
    );
  }

  /** Move the platform with the vehicle over a step in inertial space. */
  public senseOrbit(dtSec: number, vehicle: VehicleState6Dof): void {
    this.#platform.sense(
      dtSec,
      vehicle.attitude,
      vehicle.angularVelocityBodyRadPerSec,
      vehicle.imu.sensedAccelBodyMps2
    );
  }

  public stepLaunch(
    dtSec: number,
    missionTimeSec: number,
    launch: LaunchVehicleTelemetry,
    engineStopDiscrete: boolean,
    authority: LvdcAuthority
  ): LvdcLaunchCommand {
    return this.#lvdc.stepLaunch(
      dtSec,
      {
        missionTimeSec,
        inertial: this.#platform.read(),
        activeStage: launch.activeStage,
        stagePropellantKg: launch.stagePropellantKg,
        stagePropellantPct: launch.stagePropellantPct,
        holdDownReleased: launch.holdDownReleased,
        interstageAttached: launch.interstageAttached,
        lesAttached: launch.lesAttached,
        centerEngineCutoff: launch.centerEngineCutoff,
        engineStopDiscrete,
      },
      authority
    );
  }

  public stepOrbit(
    dtSec: number,
    { state, cislunar }: CislunarStepResult,
    engineStopDiscrete: boolean,
    authority: LvdcAuthority
  ): LvdcOrbitCommand {
    return this.#lvdc.stepOrbit(
      dtSec,
      {
        missionTimeSec: state.missionTimeSec,
        inertial: this.#platform.read(),
        stackConfig: cislunar.stackConfig,
        s4bPropellantKg: cislunar.s4bPropellantKg,
        engineStopDiscrete,
      },
      authority
    );
  }

  /** The command uplink from Mission Control. `false` if the LVDC refused the target. */
  public uplinkInjection(target: LvdcInjectionTarget): boolean {
    return this.#lvdc.commandInjection(target);
  }

  /** Attitude (body to inertial) the LVDC is holding in orbit. */
  public orbitAttitudeCommand(): Quat {
    return this.#lvdc.orbitAttitudeCommand();
  }

  public getSnapshot(authority?: LvdcAuthority): LvdcSnapshot {
    return this.#lvdc.getSnapshot(authority);
  }
}
