/**
 * The crewman who flies transposition and docking in `AUTO`.
 *
 * They see the clock, the docking sight and the capture light, and act with the panel switches,
 * the DSKY and the two hand controllers. The CMC's autopilot in `P20` fires the jets.
 */

import {
  DOCKED_EYE_TO_TARGET_M,
  type DockingSight,
  type DskyKey,
  type TranslationInput,
  type Vec3,
} from "../contracts";
import type { CrewAction } from "./automatedCrew";
import { MONITOR_N65_KEYS, SELECT_P00_KEYS, SELECT_P20_KEYS, START_PTC_KEYS } from "./procedures";

/** What the pilot can see. */
export interface DockingObservation {
  readonly missionTimeSec: number;
  readonly sight: DockingSight | null;
  /** The probe has latched to the drogue. */
  readonly captured: boolean;
}

/** Where the pilot finds the spacecraft on taking over. */
export type DockingSituation = "ON_SATURN" | "LOOSE" | "CAPTURED";

type Task =
  "SELECT_P20" | "SEPARATE" | "BACK_OFF" | "TURN" | "CLOSE" | "LATCH" | "RETREAT" | "REST";

/** After injection cutoff: to keying P20, and to the separation switch (s). */
const SELECT_P20_AFTER_SEC = 15;
const SEPARATE_AFTER_SEC = 30;
/** Thrust forward off the adapter, then drift clear before turning (s). */
const BACK_OFF_THRUST_SEC = 5;
const BACK_OFF_SEC = 25;
/** From capture to the extraction switch: probe retracted, twelve latches checked (s). */
const LATCH_CHECK_SEC = 30;
/** Thrust away from the S-IVB (s). */
const RETREAT_THRUST_SEC = 12;
const RETREAT_SEC = 40;

/** Stick deflection for each radian of misalignment. */
const STICK_PER_RAD = 4;
/** Drift toward the axis for each metre off it (1/s), and its limit (m/s). */
const LATERAL_RATE_PER_SEC = 0.08;
const LATERAL_LIMIT_MPS = 0.2;
/** Speed errors at which the pilot starts and stops a correction (m/s). */
const START_CORRECTION_MPS = 0.01;
const STOP_CORRECTION_MPS = 0.003;
/** Closing speed at contact, and how much faster for each metre still to go. */
const CONTACT_CLOSING_MPS = 0.1;
const CLOSING_RATE_PER_SEC = 0.012;
const CLOSING_LIMIT_MPS = 0.4;
/** Hold here until the craft are lined up (m, rad). */
const GATE_RANGE_M = 3;
const GATE_LATERAL_M = 0.12;
const GATE_ATTITUDE_RAD = 0.05;

const clamp = (x: number, limit: number): number => Math.min(limit, Math.max(-limit, x));
type Push = -1 | 0 | 1;

export class DockingPilot {
  #task: Task = "REST";
  #sinceSec = 0;
  #p20Keyed = false;
  #stick: Vec3 = [0, 0, 0];
  #hand: TranslationInput = [0, 0, 0];
  #lastOffset: { readonly tSec: number; readonly xy: readonly [number, number] } | null = null;

  /** `type` hands a key sequence to whoever is at the DSKY. */
  constructor(private readonly type: (id: string, keys: readonly DskyKey[]) => void) {}

  public get flying(): boolean {
    return this.#task !== "REST";
  }

  /** Take the controls. `P20` is keyed first whatever the computer is doing. */
  public takeOver(missionTimeSec: number, situation: DockingSituation): void {
    this.#stick = [0, 0, 0];
    this.#hand = [0, 0, 0];
    this.#lastOffset = null;
    this.#begin(
      situation === "ON_SATURN" ? "SELECT_P20" : situation === "LOOSE" ? "TURN" : "LATCH",
      missionTimeSec
    );
    this.#p20Keyed = false;
    if (situation !== "ON_SATURN") this.#selectP20();
  }

  #selectP20(): void {
    this.#p20Keyed = true;
    this.type("tde-p20", [...SELECT_P20_KEYS, ...MONITOR_N65_KEYS]);
  }

  /** Let go of the controls. */
  public standDown(): void {
    this.#task = "REST";
  }

  public step(seen: DockingObservation): CrewAction[] {
    if (this.#task === "REST") return [];
    const { missionTimeSec: now, sight, captured } = seen;
    const actions: CrewAction[] = [];

    if (captured && (this.#task === "TURN" || this.#task === "CLOSE")) this.#begin("LATCH", now);
    const elapsed = now - this.#sinceSec;

    switch (this.#task) {
      case "SELECT_P20":
        if (elapsed >= SELECT_P20_AFTER_SEC && !this.#p20Keyed) this.#selectP20();
        if (elapsed >= SEPARATE_AFTER_SEC) this.#begin("SEPARATE", now);
        break;

      case "SEPARATE":
        actions.push({ type: "OPERATE_SWITCH", switch: "CSM_LV_SEP" });
        this.#begin("BACK_OFF", now);
        break;

      case "BACK_OFF":
        this.#move(actions, [0, 0, 0], [0, 0, elapsed < BACK_OFF_THRUST_SEC ? 1 : 0]);
        if (elapsed >= BACK_OFF_SEC) this.#begin("TURN", now);
        break;

      case "TURN":
        this.#lastOffset = null;
        this.#move(actions, [0, sight ? 0 : 1, 0], [0, 0, 0]);
        if (sight) this.#begin("CLOSE", now);
        break;

      case "CLOSE":
        if (sight) this.#close(actions, now, sight);
        else this.#begin("TURN", now);
        break;

      case "LATCH":
        this.#move(actions, [0, 0, 0], [0, 0, 0]);
        if (elapsed < LATCH_CHECK_SEC) break;
        actions.push({ type: "OPERATE_SWITCH", switch: "SIVB_LM_SEP" });
        this.#begin("RETREAT", now);
        break;

      case "RETREAT":
        this.#move(actions, [0, 0, 0], [0, 0, elapsed < RETREAT_THRUST_SEC ? -1 : 0]);
        if (elapsed < RETREAT_SEC) break;
        this.type("tde-coast", [...SELECT_P00_KEYS, ...START_PTC_KEYS, ...MONITOR_N65_KEYS]);
        this.#begin("REST", now);
        break;
    }
    return actions;
  }

  /** Turn square to the target, move onto its axis, and close at a speed the probe can take. */
  #close(actions: CrewAction[], now: number, sight: DockingSight): void {
    const [turnX, turnY, turnZ] = sight.attitudeErrorRad;
    const [losX, losY] = sight.lineOfSightRad;
    const depth = sight.rangeM + DOCKED_EYE_TO_TARGET_M;
    // Off the axis by this much, once the turn still to come is allowed for.
    const [ahead, across] = [depth * Math.tan(losX), depth * Math.tan(losY)];
    const xy = [ahead - turnY * depth + turnZ * across, across + turnX * depth - turnZ * ahead] as [
      number,
      number,
    ];

    const last = this.#lastOffset;
    this.#lastOffset = { tSec: now, xy };
    const stick: Vec3 = [turnX, turnY, turnZ].map((turn) => clamp(STICK_PER_RAD * turn, 1)) as [
      number,
      number,
      number,
    ];
    if (!last || now <= last.tSec) {
      this.#move(actions, stick, this.#hand);
      return;
    }

    const sideways = xy.map((offset, i) => {
      const speed = (last.xy[i] - offset) / (now - last.tSec);
      return this.#correct(i, clamp(LATERAL_RATE_PER_SEC * offset, LATERAL_LIMIT_MPS) - speed);
    });
    const linedUp =
      Math.hypot(...xy) < GATE_LATERAL_M && Math.hypot(turnX, turnY, turnZ) < GATE_ATTITUDE_RAD;
    const toGate = sight.rangeM - GATE_RANGE_M;
    const closing = linedUp
      ? CONTACT_CLOSING_MPS + CLOSING_RATE_PER_SEC * Math.max(0, sight.rangeM)
      : 0.05 * toGate;
    const forward = this.#correct(2, clamp(closing, CLOSING_LIMIT_MPS) + sight.rangeRateMps);
    this.#move(actions, stick, [sideways[0], sideways[1], forward]);
  }

  /** Push against a speed error on one axis, and keep pushing until it is nearly gone. */
  #correct(axis: number, errorMps: number): Push {
    const pushing = this.#hand[axis] * errorMps > 0;
    const enough = Math.abs(errorMps) > (pushing ? STOP_CORRECTION_MPS : START_CORRECTION_MPS);
    return enough ? (Math.sign(errorMps) as Push) : 0;
  }

  /** Put the hand controllers here: rotation about body X, Y, Z, and translation along them. */
  #move(actions: CrewAction[], stick: Vec3, hand: TranslationInput): void {
    if (stick.some((value, i) => value !== this.#stick[i])) {
      this.#stick = stick;
      const [yawRateCmd, pitchRateCmd, rollRateCmd] = stick;
      actions.push({ type: "SET_MANUAL_INPUT", input: { yawRateCmd, pitchRateCmd, rollRateCmd } });
    }
    if (hand.some((value, i) => value !== this.#hand[i])) {
      this.#hand = hand;
      actions.push({ type: "SET_TRANSLATION", translation: hand });
    }
  }

  #begin(task: Task, missionTimeSec: number): void {
    this.#task = task;
    this.#sinceSec = missionTimeSec;
  }
}
