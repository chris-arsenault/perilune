/**
 * Eagle's ascent stage and its computer, flown together from the surface to docking, with
 * Columbia in her own orbit.
 *
 * The LGC sees the accelerometers, gimbal angles, rendezvous radar, switches and hand
 * controllers. The ascent engine and the jets obey its output channels, to the instruction at
 * which they change.
 */

import {
  AGC_MCT_SEC,
  ZERO_VEC3,
  type DockingContact,
  type DskyKey,
  type PerturbationConfig,
  type Quat,
  type Vec3,
} from "../contracts";
import type { RendezvousView } from "../crew";
import {
  AscentStageEngine,
  buildCislunarAttitude,
  DeterministicNoiseRng,
  dockingGeometry,
  dockedPose,
  lookThroughOverheadWindow,
  fallEci,
  getMoonStateEci,
  measureRendezvousRadar,
  meetDrogue,
  PROBE_RESTITUTION,
  quatInvRotateVec,
  quatMul,
  quatConj,
  quatFromAxisAngle,
  quatRotateVec,
  vecAdd,
  vecAddScaled,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  type DockingBody,
  type RendezvousRadarReading,
} from "../physics";
import type { LuminaryLgcHarness } from "./computerHarness";

/** Sensor intervals: while something thrusts or turns, and in quiet coasting (s). */
const ACTIVE_SLICE_SEC = 0.01;
const QUIET_SLICE_SEC = 0.05;
const PROCEED_HOLD_SEC = 0.12;
const QUIET_RATE_RAD_PER_SEC = 0.002;
/** Columbia keeps her nose on Eagle until this close, then holds still for the docking (m). */
const COLUMBIA_HOLD_RANGE_M = 60;
/** One-sigma error of the needles that show the line of sight turning (rad/s). */
const NEEDLE_SIGMA_RAD_PER_SEC = 2e-4;
/** How well the crew judges Columbia's distance by her size, and from how far (m). */
const EYE_RANGE_SIGMA_FRACTION = 0.03;
const EYE_RANGE_MAX_M = 500;
/** Reach of Eagle's roof about the drogue (m). */
const ROOF_RADIUS_M = 2.2;

/** How fast Columbia is turned: more than twice what following Eagle takes. */
const COLUMBIA_TURN_RAD_PER_SEC = 0.035;
/** Close in, Columbia turns again once Eagle is this far off her nose, and stops here (rad). */
const COLUMBIA_TURN_AGAIN_RAD = 0.5;
const COLUMBIA_TURNED_RAD = 0.01;

export interface ColumbiaState {
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
  readonly massKg: number;
  readonly cgBodyM: Vec3;
  /** The inertial direction Columbia rolls her +Y axis toward while she points at Eagle. */
  readonly rollReferenceEci: Vec3;
}

/** Cabin switches of the ascent stage. */
export interface AscentSwitches {
  readonly engineArmed: boolean;
  readonly radarOn: boolean;
}

/** What shut the ascent engine's valves, or that nothing was left to burn. */
export type EngineOffCause = "LGC" | "ENGINE_STOP" | "EMPTY";

/** `from` turned the shortest way toward `to`, by no more than `mostRad`. */
function turnToward(from: Quat, to: Quat, mostRad: number): Quat {
  const [w, ...axis] = quatMul(quatConj(from), to);
  const side = w < 0 ? -1 : 1;
  const angle = 2 * Math.atan2(vecNorm(axis), Math.abs(w));
  if (angle <= mostRad) return to;
  return quatMul(from, quatFromAxisAngle(vecScale(axis, side), mostRad));
}

export class AscentFlight {
  #switches: AscentSwitches = { engineArmed: false, radarOn: false };
  #columbia: ColumbiaState;
  #columbiaTurns = true;
  #contact: DockingContact | null = null;
  #lastGapM: number | null = null;
  /** Once docked: where Eagle sits on Columbia's axes, and how she is turned. */
  #docked: { readonly offsetM: Vec3; readonly turn: Quat } | null = null;
  /** Velocity the accelerometers have felt since the leg began, on the fixed axes (m/s). */
  #feltMps: Vec3 = ZERO_VEC3;
  #valvesOpen = false;
  #engineOffBy: EngineOffCause | null = null;
  #mctOwed = 0;
  #proceedHeldSec = 0;
  readonly #noise = new DeterministicNoiseRng(0x19690721);
  readonly #eye = new DeterministicNoiseRng(0x19690722);

  constructor(
    private readonly computer: LuminaryLgcHarness,
    public readonly eagle: AscentStageEngine,
    columbia: ColumbiaState,
    private readonly perturbations: () => PerturbationConfig
  ) {
    this.#columbia = columbia;
  }

  public get columbia(): ColumbiaState {
    return this.#columbia;
  }

  public get switches(): AscentSwitches {
    return this.#switches;
  }

  public get contact(): DockingContact | null {
    return this.#contact;
  }

  public get feltMps(): Vec3 {
    return this.#feltMps;
  }

  public get engineOffBy(): EngineOffCause | null {
    return this.#engineOffBy;
  }

  public get docked(): boolean {
    return this.#docked !== null;
  }

  public armEngine(): void {
    this.#switches = { ...this.#switches, engineArmed: true };
  }

  public toggleRadar(): void {
    this.#switches = { ...this.#switches, radarOn: !this.#switches.radarOn };
  }

  /** Press a DSKY key. PROCEED is a level the software polls, so a finger holds it for a moment. */
  public pressKey(key: DskyKey): void {
    if (key === "PRO") {
      this.computer.cpu.pressDskyKey(key);
      this.#proceedHeldSec = PROCEED_HOLD_SEC;
    } else {
      this.#mctOwed += this.computer.pressDskyKey(key);
    }
  }

  /** Fly `dtSec` with the computer running. Returns the memory cycles it ran. */
  public step(dtSec: number): number {
    let ran = 0;
    let left = dtSec;
    while (left > 1e-9) {
      const { state } = this.eagle;
      const outputs = this.computer.readAscentStageOutputs();
      const turning = vecNorm(state.angularVelocityBodyRadPerSec) > QUIET_RATE_RAD_PER_SEC;
      const active =
        outputs.engineOn || (outputs.rcsChannel5 | outputs.rcsChannel6) !== 0 || turning;
      const slice = Math.min(left, active ? ACTIVE_SLICE_SEC : QUIET_SLICE_SEC);

      const wanted = slice / AGC_MCT_SEC - this.#mctOwed;
      const mcts = wanted > 0 ? this.computer.advanceUntilSwitching(wanted) : 0;
      const flown = Math.min(slice, Math.max(1e-6, (mcts + this.#mctOwed) * AGC_MCT_SEC));
      this.#mctOwed += mcts - flown / AGC_MCT_SEC;
      ran += mcts;
      this.#holdProceed(flown);

      const stop = this.computer.switches.input.engineStop;
      // Once docked the simulator shuts the jets off, as the log says: no crew switch does it yet
      const jetsOpen = !this.#docked;
      const valvesOpen = outputs.engineOn && this.#switches.engineArmed && !stop;
      const wasBurning = state.aps.ignited;
      const pulses = this.eagle.step(flown, {
        apsOpen: valvesOpen,
        rcsChannel5: jetsOpen ? outputs.rcsChannel5 : 0,
        rcsChannel6: jetsOpen ? outputs.rcsChannel6 : 0,
      });
      if (this.#valvesOpen && !valvesOpen) this.#engineOffBy = stop ? "ENGINE_STOP" : "LGC";
      else if (valvesOpen && wasBurning && !this.eagle.state.aps.ignited) {
        this.#engineOffBy = "EMPTY";
      }
      this.#valvesOpen = valvesOpen;
      const { attitude, specificForceBodyMps2, site } = this.eagle.state;
      if (!site) {
        const push = quatRotateVec(attitude, specificForceBodyMps2);
        this.#feltMps = vecAddScaled(this.#feltMps, push, flown);
      }
      this.#moveColumbia(state.missionTimeSec, flown);
      this.#pushSensors(pulses);
      left -= flown;
    }
    return ran;
  }

  /** Let time pass without instructions, only the computer's clock. Attitude is held. */
  public coast(dtSec: number): void {
    const { missionTimeSec } = this.eagle.state;
    this.eagle.coast(dtSec);
    this.#moveColumbia(missionTimeSec, dtSec);
    this.computer.runClockOnly(dtSec);
    this.#pushSensors(ZERO_VEC3);
  }

  /** What the rendezvous radar reads now, or `null` without power or lock. */
  public readRadar(noise = false): RendezvousRadarReading | null {
    if (!this.#switches.radarOn || !this.eagle.state.staged) return null;
    const { positionEciM, velocityEciMps } = getMoonStateEci(this.eagle.state.missionTimeSec);
    const eagle = this.eagle.state;
    return measureRendezvousRadar(
      {
        positionM: vecSub(eagle.positionEciM, positionEciM),
        velocityMps: vecSub(eagle.velocityEciMps, velocityEciMps),
        attitude: eagle.attitude,
      },
      {
        positionM: vecSub(this.#columbia.positionEciM, positionEciM),
        velocityMps: vecSub(this.#columbia.velocityEciMps, velocityEciMps),
      },
      noise ? this.#noise : null
    );
  }

  /** What the crew sees of Columbia now. */
  public lookOut(): RendezvousView {
    const noisy = this.perturbations().radarNoise;
    const jitter = (sigma: number): number => (noisy ? sigma * this.#eye.nextGaussian() : 0);
    const eagle = this.eagle.state;
    const offset = vecSub(this.#columbia.positionEciM, eagle.positionEciM);
    const range = vecNorm(offset);
    const drift = quatInvRotateVec(
      eagle.attitude,
      vecScale(vecSub(this.#columbia.velocityEciMps, eagle.velocityEciMps), 1 / range)
    );
    const ahead = quatInvRotateVec(eagle.attitude, vecScale(offset, 1 / range))[0];
    const radar = this.readRadar(noisy);
    const [csm, lm] = this.dockingBodies();
    return {
      tape: radar && { rangeM: radar.rangeM, rangeRateMps: radar.rangeRateMps },
      needles: radar && {
        up: drift[2] + jitter(NEEDLE_SIGMA_RAD_PER_SEC),
        left: drift[1] + jitter(NEEDLE_SIGMA_RAD_PER_SEC),
      },
      byEyeM:
        range < EYE_RANGE_MAX_M && ahead > 0.7
          ? range * (1 + jitter(EYE_RANGE_SIGMA_FRACTION))
          : null,
      sight: range < EYE_RANGE_MAX_M ? lookThroughOverheadWindow(lm, csm) : null,
    };
  }

  /** Columbia and Eagle as the probe and drogue see each other. */
  public dockingBodies(): readonly [csm: DockingBody, lm: DockingBody] {
    const eagle = this.eagle.state;
    const { cgBodyM } = eagle.mass;
    const csmCg = this.#columbia.cgBodyM;
    const origin = (position: Vec3, attitude: Quat, cg: Vec3): Vec3 =>
      vecSub(position, quatRotateVec(attitude, cg));
    return [
      {
        originM: origin(this.#columbia.positionEciM, this.#columbia.attitude, csmCg),
        velocityMps: this.#columbia.velocityEciMps,
        attitude: this.#columbia.attitude,
        omegaBody: ZERO_VEC3,
        cgBodyM: csmCg,
      },
      {
        originM: origin(eagle.positionEciM, eagle.attitude, cgBodyM),
        velocityMps: eagle.velocityEciMps,
        attitude: eagle.attitude,
        omegaBody: eagle.angularVelocityBodyRadPerSec,
        cgBodyM,
      },
    ];
  }

  #holdProceed(dtSec: number): void {
    if (this.#proceedHeldSec <= 0) return;
    this.#proceedHeldSec -= dtSec;
    if (this.#proceedHeldSec <= 0) this.computer.cpu.releaseDskyProceed();
  }

  #pushSensors(pipaDeltaPulses: Vec3): void {
    const { imu, site } = this.eagle.state;
    this.computer.pushAscentStage({
      imu,
      pipaDeltaPulses,
      standingOnMoon: site !== null,
      translation: this.computer.switches.translation,
      radar: this.readRadar(this.perturbations().radarNoise),
    });
  }

  #moveColumbia(tSec: number, dtSec: number): void {
    const c = this.#columbia;
    const next = fallEci(c.positionEciM, c.velocityEciMps, tSec, dtSec, this.perturbations());
    const toEagle = vecSub(this.eagle.state.positionEciM, next.positionEciM);
    // Mike Collins's part, played by the simulator: point the docking probe at Eagle, rolled so
    // that Eagle can meet it without turning her middle gimbal.
    // Close in she holds still for Eagle to line up, unless Eagle has drifted well round her.
    const nose = quatRotateVec(c.attitude, [0, 0, 1]);
    const offNoseRad = Math.acos(Math.min(1, Math.max(-1, vecDot(nose, vecNormalize(toEagle)))));
    if (vecNorm(toEagle) >= COLUMBIA_HOLD_RANGE_M || offNoseRad > COLUMBIA_TURN_AGAIN_RAD) {
      this.#columbiaTurns = true;
    } else if (offNoseRad < COLUMBIA_TURNED_RAD) this.#columbiaTurns = false;
    const attitude =
      this.#docked || !this.#columbiaTurns
        ? c.attitude
        : turnToward(
            c.attitude,
            buildCislunarAttitude(vecNormalize(toEagle), c.rollReferenceEci),
            COLUMBIA_TURN_RAD_PER_SEC * dtSec
          );
    this.#columbia = { ...c, ...next, attitude };
    if (this.#docked) {
      const { offsetM, turn } = this.#docked;
      this.eagle.carry(
        vecAdd(next.positionEciM, quatRotateVec(attitude, offsetM)),
        next.velocityEciMps,
        quatMul(attitude, turn)
      );
    } else if (vecNorm(toEagle) < COLUMBIA_HOLD_RANGE_M) this.#watchForContact();
  }

  #watchForContact(): void {
    const [csm, lm] = this.dockingBodies();
    const geometry = dockingGeometry(csm, lm);
    const reached =
      this.#lastGapM !== null &&
      this.#lastGapM > 0 &&
      geometry.gapM <= 0 &&
      vecNorm(geometry.lateralM) < ROOF_RADIUS_M;
    this.#lastGapM = geometry.gapM;
    if (!reached) return;

    const contact = meetDrogue(geometry, this.eagle.state.missionTimeSec);
    this.#contact = contact;
    const { mass, angularVelocityBodyRadPerSec } = this.eagle.state;
    const eagleKg = mass.totalMassKg;
    const csmKg = this.#columbia.massKg;
    if (!contact.captured) {
      const axis = quatRotateVec(lm.attitude, [0, 0, 1]);
      const impulse =
        ((1 + PROBE_RESTITUTION) * Math.max(0, contact.closingMps) * csmKg * eagleKg) /
        (csmKg + eagleKg);
      this.#columbia = {
        ...this.#columbia,
        velocityEciMps: vecAddScaled(csm.velocityMps, axis, impulse / csmKg),
      };
      this.eagle.strike(
        vecAddScaled(lm.velocityMps, axis, -impulse / eagleKg),
        angularVelocityBodyRadPerSec
      );
      return;
    }
    // The probe draws in and the latches close, collar against collar
    this.#docked = dockedPose(csm.cgBodyM, mass.cgBodyM);
    const common = vecScale(
      vecAdd(vecScale(csm.velocityMps, csmKg), vecScale(lm.velocityMps, eagleKg)),
      1 / (csmKg + eagleKg)
    );
    this.#columbia = { ...this.#columbia, velocityEciMps: common };
    this.eagle.strike(common, ZERO_VEC3);
  }
}
