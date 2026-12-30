/**
 * Unified scripted Apollo 11 crew across Launch, Cislunar, Powered Descent, and Earth Return.
 *
 * Pure `crew/` domain module: depends ONLY on `../contracts` and sibling `crew/` modules.
 * Never imports `physics/`, `fsw/`, `agc/`, `sim/`, or `mission-control/`.
 */

import type { CrewTapeEvent, MissionLegId } from "../contracts";
import { AutomatedCrew, type CrewAction, type CrewObservation } from "./automatedCrew";
import { buildContinuousCrewCallout, type ContinuousMilestoneCalloutId } from "./cislunarCrewTape";
import { DockingPilot, type DockingObservation } from "./dockingPilot";
import { FlightCrew } from "./flightCrew";
import { APOLLO11_PROCEDURES, LAUNCH_PROCEDURES } from "./procedures";
import { buildReentryCrewCallout, type ReentryMilestoneCalloutId } from "./reentryCrewTape";

/** Result returned when resuming `AUTO` from `MANUAL` finds the ship or computer misaligned. */
export interface AutoResumeAlignmentCheck {
  readonly outOfAlignment: boolean;
  readonly detail: string;
}

/** Attitude rate ceiling above which resuming `AUTO` logs an out-of-alignment warning (deg/s). */
const AUTO_RESUME_MAX_RATE_DPS = 10;

export class ApolloCrew {
  public readonly launch = new AutomatedCrew(LAUNCH_PROCEDURES);
  public readonly cislunar = new AutomatedCrew([]);
  public readonly descent = new AutomatedCrew(APOLLO11_PROCEDURES);
  public readonly return = new AutomatedCrew([]);
  public readonly dockingPilot: DockingPilot;
  public readonly flight = new FlightCrew();

  public activeContinuousCallout: CrewTapeEvent | null = null;
  public returnActiveCallout: CrewTapeEvent | null = null;

  constructor(private readonly getCislunarTimeSec: () => number = () => 0) {
    this.dockingPilot = new DockingPilot((id, keys) => {
      const missionTimeSec = this.getCislunarTimeSec();
      this.cislunar.scheduleProcedure({ id, missionTimeSec, keys });
    });
  }

  /** Reset shared crew state across legs (optionally resetting each leg keyboard to `missionTimeSec`). */
  public resetAll(missionTimeSec?: number): void {
    this.dockingPilot.standDown();
    this.flight.resetAll();
    this.activeContinuousCallout = null;
    this.returnActiveCallout = null;
    if (missionTimeSec !== undefined) {
      this.launch.takeOver(missionTimeSec);
      this.cislunar.resetDynamic(missionTimeSec);
      this.descent.takeOver(missionTimeSec);
      this.return.resetDynamic(missionTimeSec);
    }
  }

  public resetForLaunch(missionTimeSec: number): void {
    this.launch.takeOver(missionTimeSec);
  }

  public resetForCislunar(missionTimeSec: number): void {
    this.cislunar.resetDynamic(missionTimeSec);
  }

  public resetForDescent(missionTimeSec: number): void {
    this.descent.takeOver(missionTimeSec);
    this.activeContinuousCallout = null;
  }

  public resetForReturn(missionTimeSec: number): void {
    this.return.resetDynamic(missionTimeSec);
  }

  /** Handle `MANUAL -> AUTO` takeover for the active mission leg. */
  public resumeAuto(activeLeg: MissionLegId, missionTimeSec: number): void {
    switch (activeLeg) {
      case "LAUNCH":
        this.launch.takeOver(missionTimeSec);
        break;
      case "CISLUNAR":
        this.cislunar.resumeDynamic(missionTimeSec);
        break;
      case "DESCENT":
        this.descent.takeOver(missionTimeSec);
        break;
      case "RETURN":
        this.return.resumeDynamic(missionTimeSec);
        break;
      case "ASCENT":
        break;
    }
  }

  /**
   * Pure alignment check for `MANUAL -> AUTO` resumption.
   * Returns `null` when aligned, or `{ outOfAlignment: true, detail }` matching the
   * `"AUTO RESUMED OUT OF ALIGNMENT"` event log message.
   */
  public checkAutoResumeAlignment(
    expectedPrograms: readonly number[] | null,
    activeProg: number,
    maxBodyRateDps: number
  ): AutoResumeAlignmentCheck | null {
    const mismatch = expectedPrograms !== null && !expectedPrograms.includes(activeProg);
    const highRate = maxBodyRateDps > AUTO_RESUME_MAX_RATE_DPS;
    if (!mismatch && !highRate) return null;

    const reasons: string[] = [];
    if (mismatch) {
      reasons.push(
        `computer shows P${String(activeProg).padStart(2, "0")} (expected ${expectedPrograms.map((p) => `P${String(p).padStart(2, "0")}`).join("/")})`
      );
    }
    if (highRate) {
      reasons.push(`attitude rate ${maxBodyRateDps.toFixed(1)} deg/s`);
    }
    return {
      outOfAlignment: true,
      detail: `Resumed AUTO from MANUAL with ${reasons.join(" and ")}. Continuing forward script from current mission time.`,
    };
  }

  public stepLaunch(obs: CrewObservation): CrewAction[] {
    return this.launch.step(obs);
  }

  public stepCislunar(obs: CrewObservation): CrewAction[] {
    return this.cislunar.step(obs);
  }

  public stepDescent(obs: CrewObservation): CrewAction[] {
    return this.descent.step(obs);
  }

  public stepReturn(obs: CrewObservation): CrewAction[] {
    return this.return.step(obs);
  }

  public stepDocking(obs: DockingObservation): CrewAction[] {
    return this.dockingPilot.step(obs);
  }

  public triggerContinuousCallout(
    id: ContinuousMilestoneCalloutId,
    missionTimeSec: number,
    getSec: number
  ): CrewTapeEvent {
    const callout = buildContinuousCrewCallout(id, missionTimeSec, getSec);
    this.activeContinuousCallout = callout;
    return callout;
  }

  public triggerReturnCallout(
    id: ReentryMilestoneCalloutId,
    missionTimeSec: number,
    getSec: number
  ): CrewTapeEvent {
    const callout = buildReentryCrewCallout(id, missionTimeSec, getSec);
    this.returnActiveCallout = callout;
    return callout;
  }

  public clearReturnCallout(): void {
    this.returnActiveCallout = null;
  }

  public isCislunarTyping(nowSec: number): boolean {
    return this.cislunar.isTyping(nowSec);
  }

  public isReturnTyping(nowSec: number): boolean {
    return this.return.isTyping(nowSec);
  }
}
