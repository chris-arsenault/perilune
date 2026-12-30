/**
 * Scripted crew procedure scheduler for Cislunar, Lunar Orbit / DOI / PDI, and Earth Return / Entry.
 *
 * Parallel to `AscentCrew`: observes only the clock, DSKY program / `UPLINK ACTY` lamp, received
 * PADs, and pre-launch flight-plan times, and queues genuine DSKY key sequences and cockpit switch
 * actions onto `AutomatedCrew`. Never inspects computer erasable memory or ground trajectory
 * predictors.
 */

import type { BurnId, DescentPad, DskyKey, EntryPad, ManeuverPad } from "../contracts";
import type { AutomatedCrew } from "./automatedCrew";
import {
  AFTER_UPLINK_SEC,
  DESCENT_PAD_ENTRY_SEC,
  P61_LEAD_SEC,
  P62_LEAD_SEC,
  PAD_ENTRY_LEAD_SEC,
  PLATFORM_TORQUE_MARGIN_SEC,
  platformTurnSec,
  TLI_PAD_ENTRY_LEAD_SEC,
} from "./crewTimetable";
import {
  entryPadKeys,
  ignitionTimeKeys,
  injectionPadKeys,
  maneuverPadKeys,
  platformTorqueKeys,
  REENTRY_MILESTONE_KEYS,
  SELECT_P00_KEYS,
  SELECT_P63_KEYS,
  START_PTC_KEYS,
} from "./procedures";

export type EntryCrewStep = "PLATFORM" | "P61" | "P62" | "SEPARATE" | "DONE";

export type CoastBurnAction = "PLATFORM_TURN" | "KEYED_BURN" | "NO_PAD" | null;

export type EntryPrepAction = "NO_PAD" | "PLATFORM_TURN" | "P61" | "P62" | "SEPARATE" | null;

export type PostBurnCoastKind = "MCC2" | "TEI_COAST" | "TEI_STUCK" | "MCC5";

export class FlightCrew {
  #injectionKeyed = false;
  #platformTurnedFor: BurnId | null = null;
  #clearedP40 = false;
  #sawDescentUplink = false;
  #descentPadKeyedSec: number | null = null;
  #entryStep: EntryCrewStep = "PLATFORM";

  public resetAll(): void {
    this.#injectionKeyed = false;
    this.#platformTurnedFor = null;
    this.#clearedP40 = false;
    this.#sawDescentUplink = false;
    this.#descentPadKeyedSec = null;
    this.#entryStep = "PLATFORM";
  }

  public resetDescentPrep(): void {
    this.#sawDescentUplink = false;
    this.#descentPadKeyedSec = null;
  }

  public resetEntryPrep(step: EntryCrewStep = "PLATFORM"): void {
    this.#entryStep = step;
  }

  public markInjectionKeyed(): void {
    this.#injectionKeyed = true;
  }

  public markEntryDone(): void {
    this.#entryStep = "DONE";
  }

  public get isInjectionKeyed(): boolean {
    return this.#injectionKeyed;
  }

  public get entryStep(): EntryCrewStep {
    return this.#entryStep;
  }

  public isPlatformTurnedFor(burn: BurnId | undefined): boolean {
    return burn !== undefined && this.#platformTurnedFor === burn;
  }

  public isKeyingDescentPad(nowSec: number): boolean {
    return this.#descentPadKeyedSec !== null && nowSec < this.#descentPadKeyedSec;
  }

  /** Next time the crew will start keying the TLI PAD in parking orbit, or `null`. */
  public nextParkingOrbitKeySec(nowSec: number, pad: ManeuverPad | null): number | null {
    if (!pad || this.#injectionKeyed || pad.tIgnSec <= nowSec) return null;
    return pad.tIgnSec - TLI_PAD_ENTRY_LEAD_SEC;
  }

  /** Key the TLI injection PAD into P15 when lead time arrives. */
  public stepParkingOrbit(
    missionTimeSec: number,
    pad: ManeuverPad | null,
    keyboard: AutomatedCrew
  ): boolean {
    if (
      !pad ||
      this.#injectionKeyed ||
      missionTimeSec < pad.tIgnSec - TLI_PAD_ENTRY_LEAD_SEC ||
      missionTimeSec >= pad.tIgnSec
    ) {
      return false;
    }
    this.#injectionKeyed = true;
    keyboard.scheduleProcedure({
      id: "epo-p15",
      missionTimeSec,
      keys: injectionPadKeys(pad),
    });
    return true;
  }

  /** Next time the crew starts torquing the platform or keying a coast burn, or `null`. */
  public nextCoastBurnKeySec(
    burn: BurnId | undefined,
    pad: ManeuverPad | null,
    burnTimeSec: number
  ): number | null {
    if (!burn) return null;
    const torque = pad?.gyroTorqueDeg;
    const torqueSec =
      torque && this.#platformTurnedFor !== burn
        ? platformTurnSec(torque) + PLATFORM_TORQUE_MARGIN_SEC
        : 0;
    return burnTimeSec - PAD_ENTRY_LEAD_SEC - torqueSec;
  }

  /** Turn the platform if the PAD calls for it, then key the coast burn into the CMC. */
  public stepCoastBurn(args: {
    readonly missionTimeSec: number;
    readonly burn: BurnId | undefined;
    readonly pad: ManeuverPad | null;
    readonly burnTimeSec: number;
    readonly keyboard: AutomatedCrew;
  }): CoastBurnAction {
    const { missionTimeSec, burn, pad, burnTimeSec, keyboard } = args;
    const startSec = this.nextCoastBurnKeySec(burn, pad, burnTimeSec);
    if (!burn || startSec === null || missionTimeSec < startSec) return null;

    if (pad?.gyroTorqueDeg && this.#platformTurnedFor !== burn) {
      this.#platformTurnedFor = burn;
      keyboard.scheduleProcedure({
        id: `cont-${burn}-platform`,
        missionTimeSec,
        keys: platformTorqueKeys(pad.gyroTorqueDeg),
      });
      return "PLATFORM_TURN";
    }

    if (!pad) return "NO_PAD";

    keyboard.scheduleProcedure({
      id: `cont-${burn}-pad`,
      missionTimeSec,
      keys: maneuverPadKeys(pad),
    });
    return "KEYED_BURN";
  }

  /** Schedule post-burn coast monitor / PTC keys on the CMC keyboard. */
  public schedulePostBurnCoast(
    kind: PostBurnCoastKind,
    missionTimeSec: number,
    keyboard: AutomatedCrew
  ): void {
    if (kind === "MCC2") {
      keyboard.scheduleProcedure({ id: "ptc", missionTimeSec, keys: START_PTC_KEYS });
      return;
    }
    const { P00_COAST_MONITOR, P00_COAST_PTC } = REENTRY_MILESTONE_KEYS;
    if (kind === "TEI_COAST" || kind === "TEI_STUCK") {
      keyboard.scheduleProcedure({
        id: "return-post-tei-p00-n62",
        missionTimeSec: missionTimeSec + 1.0,
        keys: kind === "TEI_STUCK" ? P00_COAST_MONITOR : P00_COAST_PTC,
      });
      return;
    }
    keyboard.scheduleProcedure({
      id: "return-post-mcc-p00-n62",
      missionTimeSec: missionTimeSec + 1.0,
      keys: P00_COAST_PTC,
    });
  }

  /** Schedule entry DSKY monitor display (`N64` after SM separation, `N67` in final phase). */
  public scheduleEntryMonitor(
    kind: "N64" | "N67",
    missionTimeSec: number,
    keyboard: AutomatedCrew
  ): void {
    keyboard.scheduleProcedure({
      id: kind === "N64" ? "return-n64" : "return-n67",
      missionTimeSec: missionTimeSec + 1.0,
      keys:
        kind === "N64"
          ? REENTRY_MILESTONE_KEYS.ENTRY_N64_MONITOR
          : REENTRY_MILESTONE_KEYS.FINAL_N67_MONITOR,
    });
  }

  /**
   * In `AUTO`, if Columbia's DSKY shows `P40` still holding a burn at undocking time,
   * key `V37E00E` before Eagle separates. Observes the DSKY program display only.
   */
  public stepClearP40BeforeUndock(args: {
    readonly missionTimeSec: number;
    readonly dskyProg: string;
    readonly tToUndockSec: number;
    readonly clearWindowSec: number;
    readonly isAuto: boolean;
    readonly keyboard: AutomatedCrew;
  }): { readonly holding: boolean; readonly justScheduled: boolean } {
    const { missionTimeSec, dskyProg, tToUndockSec, clearWindowSec, isAuto, keyboard } = args;
    if (!isAuto || dskyProg !== "40" || tToUndockSec < -clearWindowSec) {
      return { holding: false, justScheduled: false };
    }
    if (!this.#clearedP40) {
      this.#clearedP40 = true;
      keyboard.scheduleProcedure({
        id: "cont-undock-p00",
        missionTimeSec,
        keys: SELECT_P00_KEYS,
      });
      return { holding: true, justScheduled: true };
    }
    return { holding: true, justScheduled: false };
  }

  /** Key the DOI PAD into the LGC at the standard lead time before ignition. */
  public stepDoiPrep(
    missionTimeSec: number,
    pad: ManeuverPad | null,
    keyboard: AutomatedCrew
  ): boolean {
    if (!pad || missionTimeSec < pad.tIgnSec - PAD_ENTRY_LEAD_SEC) return false;
    keyboard.scheduleProcedure({
      id: "cont-DOI-pad",
      missionTimeSec,
      keys: maneuverPadKeys(pad),
    });
    return true;
  }

  /**
   * Watch the DSKY `UPLINK ACTY` indicator and received Descent PAD; once the uplink finishes
   * clocking in, schedule keying the ignition time and selecting P63.
   */
  public stepDescentPrep(args: {
    readonly missionTimeSec: number;
    readonly pad: DescentPad | null;
    readonly uplinkBusy: boolean;
    readonly keyboard: AutomatedCrew;
  }): boolean {
    const { missionTimeSec, pad, uplinkBusy, keyboard } = args;
    if (uplinkBusy) this.#sawDescentUplink = true;
    if (!pad || pad.stateVectorLater || uplinkBusy || !this.#sawDescentUplink) return false;
    if (this.#descentPadKeyedSec !== null) return false;
    this.#descentPadKeyedSec = missionTimeSec + AFTER_UPLINK_SEC + DESCENT_PAD_ENTRY_SEC;
    keyboard.scheduleProcedure({
      id: "cont-PDI-tig",
      missionTimeSec: missionTimeSec + AFTER_UPLINK_SEC,
      keys: ignitionTimeKeys(pad.tIgnSec),
    });
    keyboard.scheduleProcedure({
      id: "cont-PDI-p63",
      missionTimeSec: Math.max(pad.selectP63Sec, this.#descentPadKeyedSec),
      keys: SELECT_P63_KEYS,
    });
    return true;
  }

  /**
   * Next time the crew takes a step towards Earth entry, or `null`.
   * Uses the received Entry PAD when present, or the pre-launch flight-plan separation time
   * when no PAD arrived — never a ground-oracle trajectory predictor.
   */
  public nextEntryStepSec(
    mccCompleted: boolean,
    pad: EntryPad | null,
    plannedSeparationSec: number
  ): number | null {
    if (!mccCompleted || this.#entryStep === "DONE") return null;
    const separationSec = pad?.tSeparationSec ?? plannedSeparationSec;
    switch (this.#entryStep) {
      case "PLATFORM": {
        const turnSec = pad ? platformTurnSec(pad.gyroTorqueDeg) : 0;
        return separationSec - P61_LEAD_SEC - turnSec - PLATFORM_TORQUE_MARGIN_SEC;
      }
      case "P61":
        return separationSec - P61_LEAD_SEC;
      case "P62":
        return separationSec - P62_LEAD_SEC;
      case "SEPARATE":
        return separationSec;
    }
  }

  /** Work through Earth entry prep: platform alignment, P61, P62, and CM/SM separation switch. */
  public stepEntryPrep(args: {
    readonly missionTimeSec: number;
    readonly mccCompleted: boolean;
    readonly pad: EntryPad | null;
    readonly plannedSeparationSec: number;
    readonly keyboard: AutomatedCrew;
  }): EntryPrepAction {
    const { missionTimeSec, mccCompleted, pad, plannedSeparationSec, keyboard } = args;
    const dueSec = this.nextEntryStepSec(mccCompleted, pad, plannedSeparationSec);
    if (dueSec === null || missionTimeSec < dueSec) return null;

    const schedule = (id: string, keys: readonly DskyKey[], action?: "SEPARATE_SM") =>
      keyboard.scheduleProcedure({ id, missionTimeSec, keys, action });

    switch (this.#entryStep) {
      case "PLATFORM":
        this.#entryStep = "P61";
        if (!pad) return "NO_PAD";
        schedule("return-entry-platform", platformTorqueKeys(pad.gyroTorqueDeg));
        return "PLATFORM_TURN";
      case "P61":
        this.#entryStep = "P62";
        schedule(
          "return-p61-prep",
          pad ? entryPadKeys(pad) : REENTRY_MILESTONE_KEYS.P61_ENTRY_PREP
        );
        return "P61";
      case "P62":
        this.#entryStep = "SEPARATE";
        schedule("return-p62-smsep", REENTRY_MILESTONE_KEYS.P62_SM_SEP);
        return "P62";
      case "SEPARATE":
        this.#entryStep = "DONE";
        schedule("return-cm-sm-sep", [], "SEPARATE_SM");
        return "SEPARATE";
      default:
        return null;
    }
  }
}
