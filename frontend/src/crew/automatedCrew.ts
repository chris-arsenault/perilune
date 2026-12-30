/**
 * The scripted Apollo 11 crew that acts in `AUTO` mode.
 *
 * It sees only what a crew member sees (the clock and the DSKY) and acts only through
 * `CrewAction`s, which the simulation feeds to the same switches and keys a person uses.
 * Everything runs on mission time, so a flight is identical at any time warp.
 */

import type { DskyKey, SimCommand } from "../contracts";
import { APOLLO11_PROCEDURES, SELECT_P68_KEYS, type CrewProcedure } from "./procedures";

/** What the crew can see. */
export interface CrewObservation {
  missionTimeSec: number;
  /** DSKY `PROG` caution lamp. */
  progLampLit: boolean;
  /** Out of the window and through the floor: the ship stands still on the surface. */
  onSurface?: boolean;
}

/** The crew's hands: the subset of commands that are physical cockpit inputs. */
export type CrewAction = Extract<
  SimCommand,
  {
    type:
      | "DSKY_KEY"
      | "SET_MANUAL_INPUT"
      | "SET_TRANSLATION"
      | "OPERATE_SWITCH"
      | "SET_CONTROL_MODE"
      | "ROD_CLICK"
      | "REDESIGNATE_LPD"
      | "ENGINE_STOP"
      | "SEPARATE_SM";
  }
>;

/** Time from the `PROG` lamp lighting to the crew pressing `KEY REL`. */
export const ALARM_REACTION_SEC = 1.6;

/** Time from coming to rest on the surface to telling the LGC so. */
export const LANDING_CONFIRM_SEC = 2.0;

/** Time between keys in a typed sequence. */
export const KEY_INTERVAL_SEC = 0.2;

export class AutomatedCrew {
  private pendingProcedures: CrewProcedure[] = [];
  private keyQueue: DskyKey[] = [];
  /** The procedures those keys belong to, the one being typed first. */
  private underway: (readonly DskyKey[])[] = [];
  /** The procedure last typed again because an alarm broke into it. */
  private retyped: readonly DskyKey[] | null = null;
  private nextKeySec = 0;
  private lampSeenSec: number | null = null;
  private alarmAnswered = false;
  private landingConfirmed = false;

  constructor(private readonly procedures: readonly CrewProcedure[] = APOLLO11_PROCEDURES) {}

  /** Take the controls at `missionTimeSec`. Procedures already past are not replayed. */
  public takeOver(missionTimeSec: number): void {
    this.pendingProcedures = this.procedures.filter((p) => p.missionTimeSec >= missionTimeSec);
    this.landingConfirmed = false;
    this.keyQueue = [];
    this.underway = [];
    this.retyped = null;
    this.nextKeySec = missionTimeSec;
    this.lampSeenSec = null;
    this.alarmAnswered = false;
  }

  /**
   * Reset crew state for dynamically scheduled continuous-mission procedures starting at
   * `missionTimeSec` (clears static preset procedures without advancing `nextKeySec` into the future).
   */
  public resetDynamic(missionTimeSec: number): void {
    this.pendingProcedures = [];
    this.keyQueue = [];
    this.underway = [];
    this.retyped = null;
    this.nextKeySec = missionTimeSec;
    this.lampSeenSec = null;
    this.alarmAnswered = false;
  }

  /**
   * Resume dynamically scheduled procedures when returning from `MANUAL` to `AUTO`,
   * preserving upcoming procedures (`missionTimeSec >= now`) while discarding past ones.
   */
  public resumeDynamic(missionTimeSec: number): void {
    this.pendingProcedures = this.pendingProcedures.filter(
      (p) => p.missionTimeSec >= missionTimeSec
    );
    this.keyQueue = [];
    this.underway = [];
    this.retyped = null;
    this.nextKeySec = missionTimeSec;
    this.lampSeenSec = null;
    this.alarmAnswered = false;
  }

  /**
   * Dynamically enqueue an upcoming DSKY procedure at a flight-solved mission timestamp
   * (e.g., dynamically computed TLI countdown, MCC-2, LOI-2, LM Undocking, or DOI burn).
   * Duplicate procedure IDs are ignored so transitions never double-type.
   */
  public scheduleProcedure(procedure: CrewProcedure): void {
    if (this.pendingProcedures.some((p) => p.id === procedure.id)) {
      return;
    }
    this.pendingProcedures.push(procedure);
    this.pendingProcedures.sort((a, b) => a.missionTimeSec - b.missionTimeSec);
  }

  /** Take a procedure off the list, if its first key has not been pressed. */
  public cancelProcedure(id: string): void {
    this.pendingProcedures = this.pendingProcedures.filter((p) => p.id !== id);
  }

  /** Keys being typed, or due within `soonSec`. */
  public isTyping(missionTimeSec: number, soonSec = 5): boolean {
    const next = this.pendingProcedures.at(0);
    return this.keyQueue.length > 0 || (!!next && next.missionTimeSec <= missionTimeSec + soonSec);
  }

  /** Observe one tick and return the inputs made during it. */
  public step(seen: CrewObservation): CrewAction[] {
    const now = seen.missionTimeSec;
    const actions: CrewAction[] = [];

    if (seen.onSurface && !this.landingConfirmed) {
      this.landingConfirmed = true;
      this.scheduleProcedure({
        id: "confirm-landing",
        missionTimeSec: now + LANDING_CONFIRM_SEC,
        keys: SELECT_P68_KEYS,
      });
    }

    while (this.pendingProcedures.length > 0 && this.pendingProcedures[0].missionTimeSec <= now) {
      const { keys, action } = this.pendingProcedures.shift()!;
      this.keyQueue.push(...keys);
      if (keys.length > 0) this.underway.push(keys);
      if (action) actions.push({ type: action });
    }

    if (!seen.progLampLit) {
      this.lampSeenSec = null;
      this.alarmAnswered = false;
    } else if (this.lampSeenSec === null) {
      this.lampSeenSec = now;
    } else if (!this.alarmAnswered && now - this.lampSeenSec >= ALARM_REACTION_SEC) {
      this.alarmAnswered = true;
      this.answerAlarm();
    }

    if (this.keyQueue.length === 0 || now < this.nextKeySec) return actions;
    this.nextKeySec = now + KEY_INTERVAL_SEC;
    const key = this.keyQueue.shift()!;
    if (this.keyQueue.length <= this.underway.slice(1).flat().length) this.underway.shift();
    return [...actions, { type: "DSKY_KEY", key }];
  }

  /**
   * `KEY REL` ends a data load, so a procedure it breaks into is typed again from its first key.
   * Only once: the procedure may be what raises the alarm.
   */
  private answerAlarm(): void {
    if (this.underway.length > 0 && this.underway[0] === this.retyped) this.underway.shift();
    this.retyped = this.underway[0] ?? null;
    this.keyQueue = ["KEY_REL", ...this.underway.flat()];
  }
}
