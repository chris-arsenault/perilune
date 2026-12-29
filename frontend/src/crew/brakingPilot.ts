/**
 * Eagle's commander on the last kilometres to Columbia: braking, stopping close by, turning the
 * roof hatch toward her, and docking.
 *
 * They fly on the radar tape meters, the needles that show the line of sight turning, and what
 * they see through the windows, and act with the two hand controllers. The LGC fires the jets.
 */

import {
  DOCKED_EYE_TO_TARGET_M,
  type DockingSight,
  type TranslationInput,
  type Vec3,
} from "../contracts";
import type { CrewAction } from "./automatedCrew";

/** What the cabin's instruments and windows show of Columbia. */
export interface RendezvousView {
  /** Tape meters, driven by the rendezvous radar. */
  readonly tape: { readonly rangeM: number; readonly rangeRateMps: number } | null;
  /** Cross-pointer needles: how fast the line of sight turns toward body +Z and +Y (rad/s). */
  readonly needles: { readonly up: number; readonly left: number } | null;
  /** Columbia's distance judged by eye through the forward windows (m). */
  readonly byEyeM: number | null;
  /** The docking sight in the overhead window. */
  readonly sight: DockingSight | null;
}

/** The braking gates: inside each range (m), close no faster than this (m/s). */
const BRAKING_GATES: readonly (readonly [rangeM: number, closingMps: number])[] = [
  [1_830, 9.1],
  [915, 6.1],
  [460, 3],
  [230, 1.5],
  [110, 0.7],
  [60, 0.3],
  [42, 0],
];
/** Inside this range the crew also stops any sideways drift (m). */
const LINE_OF_SIGHT_RANGE_M = 5_000;
/** Slowest closing worth waiting for (m/s), and the range at which it applies (m). */
const LEAST_CLOSING = { far: 3, near: 0.3 } as const;
const STOP_RANGE_M = 45;
const STOPPED_MPS = 0.12;
/** How long to watch the instruments before acting, and to let them settle after a push (s). */
const WATCH_SEC = 1.5;
const SETTLE_SEC = 0.3;
/** What the crew knows of the jets: speed gained per second of push along X, Y and Z (m/s²). */
const PUSH_MPS2: Vec3 = [0.34, 0.34, 0.68];

/** Stick deflections for turning and for lining up, both beyond the detent. */
const TURN_STICK = 0.3;
const FINE_STICK = 0.2;
/** Misalignment at which the pilot starts and stops turning (rad): the hold drifts by 2 degrees. */
const STEER_START_RAD = 0.045;
const STEER_STOP_RAD = 0.012;
/** Drift toward the docking axis for each metre off it (1/s), and its limit (m/s). */
const LATERAL_RATE_PER_SEC = 0.12;
const LATERAL_LIMIT_MPS = 0.15;
/** One push on the controller changes Eagle's speed by about 0.03 m/s across and 0.07 along. */
const ACROSS_ERROR_MPS = 0.025;
const ALONG_ERROR_MPS = 0.045;
/** Closing speed at contact, and how much faster for each metre still to go. */
const CONTACT_CLOSING_MPS = 0.12;
const CLOSING_RATE_PER_SEC = 0.01;
const CLOSING_LIMIT_MPS = 0.4;
/** Hold here until the craft are lined up (m, rad). */
const GATE_RANGE_M = 3;
const GATE_LATERAL_M = 0.22;
const GATE_ATTITUDE_RAD = 0.08;
/** Shortest push the autopilot is sure to see: it samples the controller every 0.1 s (s). */
const PUSH_SEC = 0.11;
/** After a push, wait to see what it did (s). */
const LOOK_SEC = 0.6;

const CENTRED: TranslationInput = [0, 0, 0];
type Push = -1 | 0 | 1;
const sign = (x: number): Push => Math.sign(x) as Push;
const clamp = (x: number, limit: number): number => Math.min(limit, Math.max(-limit, x));

type Task = "REST" | "BRAKE" | "TURN" | "DOCK";

export class BrakingPilot {
  #task: Task = "REST";
  #stick: Vec3 = [0, 0, 0];
  #hand: TranslationInput = CENTRED;
  #lastSec: number | null = null;
  /** Averages of the instruments, and how long they have been watched. */
  #closing = 0;
  #drift = { up: 0, left: 0 };
  #watchedSec = 0;
  /** Pushes under way on the translation controller. */
  #pushes: { readonly hand: TranslationInput; readonly forSec: Vec3 } | null = null;
  #pushedSec = 0;
  #lastOffset: { readonly tSec: number; readonly xyz: Vec3 } | null = null;
  #speed: Vec3 | null = null;
  #nextPushSec = 0;
  #pushUntilSec = 0;

  public get task(): Task {
    return this.#task;
  }

  /** Take the controls for braking. */
  public takeOver(): void {
    this.#centre();
    this.#reset("BRAKE");
  }

  public standDown(): CrewAction[] {
    this.#task = "REST";
    const actions: CrewAction[] = [];
    this.#move(actions, [0, 0, 0], CENTRED);
    return actions;
  }

  /** Eagle has stopped beside Columbia and is out of P20: bring the roof round and dock. */
  public startDocking(): void {
    this.#centre();
    this.#reset("TURN");
  }

  /** Both controllers are centred whenever someone takes them over: push afresh from there. */
  #centre(): void {
    this.#stick = [0, 0, 0];
    this.#hand = CENTRED;
    this.#pushUntilSec = 0;
    this.#nextPushSec = 0;
  }

  /** Whether Eagle has stopped near enough to Columbia to go on to docking. */
  public stoppedNear(view: RendezvousView): boolean {
    return (
      this.#task === "BRAKE" &&
      view.byEyeM !== null &&
      view.byEyeM < STOP_RANGE_M &&
      this.#watchedSec >= WATCH_SEC &&
      Math.abs(this.#closing) < STOPPED_MPS
    );
  }

  public step(nowSec: number, view: RendezvousView): CrewAction[] {
    const actions: CrewAction[] = [];
    const dt = this.#lastSec === null ? 0 : nowSec - this.#lastSec;
    this.#lastSec = nowSec;
    if (this.#task === "BRAKE") this.#brake(actions, dt, view);
    else if (this.#task === "TURN") {
      if (view.sight) this.#reset("DOCK");
      else this.#move(actions, [0, TURN_STICK, 0], CENTRED);
    } else if (this.#task === "DOCK") {
      if (view.sight) this.#dock(actions, nowSec, view.sight);
      else this.#reset("TURN");
    }
    return actions;
  }

  #reset(task: Task): void {
    this.#task = task;
    this.#lastSec = null;
    this.#watchedSec = 0;
    this.#pushes = null;
    this.#lastOffset = null;
    this.#speed = null;
  }

  #brake(actions: CrewAction[], dtSec: number, { tape, needles, byEyeM }: RendezvousView): void {
    if (this.#pushes) {
      const elapsed = (this.#pushedSec += dtSec);
      const { hand, forSec } = this.#pushes;
      this.#move(
        actions,
        [0, 0, 0],
        hand.map((x, i) => (elapsed < forSec[i] ? x : 0)) as unknown as TranslationInput
      );
      if (elapsed < Math.max(...forSec) + SETTLE_SEC) return;
      this.#pushes = null;
      this.#watchedSec = 0;
    }
    if (!tape || !needles) {
      this.#watchedSec = 0;
      return;
    }
    // Average the instruments for a while before acting on them
    this.#watchedSec += dtSec;
    const follow = this.#watchedSec <= dtSec ? 1 : Math.min(1, dtSec / this.#watchedSec);
    const smooth = (old: number, now: number): number => old + Math.max(follow, 0.02) * (now - old);
    this.#closing = smooth(this.#closing, -tape.rangeRateMps);
    this.#drift = {
      up: smooth(this.#drift.up, needles.up),
      left: smooth(this.#drift.left, needles.left),
    };
    if (this.#watchedSec < WATCH_SEC) return;

    const rangeM = byEyeM ?? tape.rangeM;
    const most = BRAKING_GATES.reduce((v, [gate, speed]) => (rangeM < gate ? speed : v), Infinity);
    const { far, near } = LEAST_CLOSING;
    const least = rangeM < 42 ? -0.1 : Math.min(most * 0.6, rangeM > 1_000 ? far : near);
    const closing = this.#closing;
    const along =
      closing > most + 0.1 ? most - closing : closing < least - 0.05 ? least + 0.05 - closing : 0;
    const across = (rate: number): number => {
      const speed = rate * rangeM;
      return rangeM < LINE_OF_SIGHT_RANGE_M && Math.abs(speed) > 0.08 + 1e-4 * rangeM ? speed : 0;
    };
    const wanted: Vec3 = [along, across(this.#drift.left), across(this.#drift.up)];
    if (wanted.every((x) => x === 0)) return;
    this.#pushes = {
      hand: wanted.map(sign) as unknown as TranslationInput,
      forSec: wanted.map((x, i) => Math.abs(x) / PUSH_MPS2[i]) as unknown as Vec3,
    };
    this.#pushedSec = 0;
    this.#move(actions, [0, 0, 0], this.#pushes.hand);
  }

  /** Turn square to the target, move onto its axis, and close at a speed the probe can take. */
  #dock(actions: CrewAction[], now: number, sight: DockingSight): void {
    const [turnX, turnY, turnZ] = sight.attitudeErrorRad;
    const [losX, losY] = sight.lineOfSightRad;
    const depth = sight.rangeM + DOCKED_EYE_TO_TARGET_M;
    const [ahead, across] = [depth * Math.tan(losX), depth * Math.tan(losY)];
    // Off the axis by this much, once the turn still to come is allowed for.
    const xyz: Vec3 = [
      ahead - turnY * depth + turnZ * across,
      across + turnX * depth - turnZ * ahead,
      sight.rangeM,
    ];
    const stick: Vec3 = [this.#steer(0, turnX), this.#steer(1, turnY), this.#steer(2, turnZ)];
    const last = this.#lastOffset;
    const dt = last ? now - last.tSec : 0;
    if (!last || dt > 0.09) {
      this.#lastOffset = { tSec: now, xyz };
      if (last) {
        const speed = xyz.map((x, i) => (last.xyz[i] - x) / dt);
        const old = this.#speed ?? speed;
        this.#speed = speed.map((v, i) => old[i] + 0.4 * (v - old[i])) as unknown as Vec3;
      }
    }
    const turning = Math.hypot(turnX, turnY, turnZ);
    if (!this.#speed || now < this.#nextPushSec || turning > 0.25) {
      this.#move(actions, stick, now < this.#pushUntilSec ? this.#hand : CENTRED);
      return;
    }

    const error = (i: 0 | 1): number =>
      clamp(LATERAL_RATE_PER_SEC * xyz[i], LATERAL_LIMIT_MPS) - this.#speed![i];
    const push = (value: number, limit: number): Push =>
      Math.abs(value) > limit ? sign(value) : 0;
    const linedUp = Math.hypot(xyz[0], xyz[1]) < GATE_LATERAL_M && turning < GATE_ATTITUDE_RAD;
    const toGate = sight.rangeM - GATE_RANGE_M;
    const closing = linedUp
      ? CONTACT_CLOSING_MPS + CLOSING_RATE_PER_SEC * Math.max(0, sight.rangeM)
      : 0.03 * toGate;
    const hand: TranslationInput = [
      push(error(0), ACROSS_ERROR_MPS),
      push(error(1), ACROSS_ERROR_MPS),
      push(clamp(closing, CLOSING_LIMIT_MPS) + sight.rangeRateMps, ALONG_ERROR_MPS),
    ];
    if (hand.some((x) => x !== 0)) {
      this.#pushUntilSec = now + PUSH_SEC;
      this.#nextPushSec = now + LOOK_SEC;
      this.#speed = null;
      this.#lastOffset = null;
    }
    this.#move(actions, stick, hand);
  }

  /** Past the stick's detent until the error is gone; then the autopilot holds the attitude. */
  #steer(axis: 0 | 1 | 2, turnRad: number): number {
    const turning = this.#stick[axis] * turnRad > 0;
    if (Math.abs(turnRad) < (turning ? STEER_STOP_RAD : STEER_START_RAD)) return 0;
    return Math.sign(turnRad) * (Math.abs(turnRad) > 0.2 ? TURN_STICK : FINE_STICK);
  }

  #move(actions: CrewAction[], stick: Vec3, hand: TranslationInput): void {
    if (stick.some((value, i) => value !== this.#stick[i])) {
      this.#stick = stick;
      const [rollRateCmd, pitchRateCmd, yawRateCmd] = stick;
      actions.push({ type: "SET_MANUAL_INPUT", input: { yawRateCmd, pitchRateCmd, rollRateCmd } });
    }
    if (hand.some((value, i) => value !== this.#hand[i])) {
      this.#hand = hand;
      actions.push({ type: "SET_TRANSLATION", translation: hand });
    }
  }
}
