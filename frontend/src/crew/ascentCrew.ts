/**
 * Armstrong and Aldrin from touchdown to docking, in `AUTO`.
 *
 * They see the clock, the PAD, the DSKY and the cabin's instruments. They key the programs,
 * throw the switches, press PROCEED for each engine start, and fly the braking and docking.
 */

import type {
  AscentPad,
  DskyKey,
  DskyRegisterDisplay,
  DskyState,
  UplinkProgress,
} from "../contracts";
import { AutomatedCrew, type CrewAction } from "./automatedCrew";
import { BrakingPilot, type RendezvousView } from "./brakingPilot";
import {
  ascentPadKeys,
  coellipticKeys,
  MONITOR_N54_KEYS,
  MONITOR_N74_KEYS,
  MONITOR_N76_KEYS,
  MONITOR_N81_KEYS,
  PROCEED_KEYS,
  SELECT_P00_KEYS,
  SELECT_P68_KEYS,
  SELECT_P20_KEYS,
  SELECT_P33_KEYS,
  SELECT_P34_KEYS,
  SELECT_P35_KEYS,
  SELECT_P41_KEYS,
} from "./procedures";

/** Everything the crew can see or read. */
export interface AscentCabin extends RendezvousView {
  readonly missionTimeSec: number;
  readonly dsky: DskyState;
  /** The PAD copied down, if one has come. */
  readonly pad: AscentPad | null;
  /** What Mission Control has said of the data for the computer. */
  readonly uplink: UplinkProgress;
  /** The ascent engine's chamber pressure gauge reads thrust. */
  readonly engineRunning: boolean;
  /** The probe has latched. */
  readonly captured: boolean;
  /** Eagle still stands on the Moon. */
  readonly landed: boolean;
  /** Positions of the switches and of the ENGINE STOP button. */
  readonly radarOn: boolean;
  readonly engineStop: boolean;
}

export type RendezvousBurn = "CSI" | "CDH" | "TPI" | "MCC1" | "MCC2";

/** Where the crew finds Eagle on taking over. */
export type AscentSituation =
  "LANDED" | "COUNTDOWN" | { readonly next: RendezvousBurn } | "BRAKING";

/** What the crew says about the flight, for the log. */
export type CrewReport = (severity: "info" | "warn", title: string, detail: string) => void;

type Task =
  | "SURFACE" // On the Moon, waiting to key P12
  | "LOADED" // P12 keyed: check that it counts
  | "COUNTDOWN"
  | "ASCENT"
  | "INSERTED"
  | "TRACK" // P20, until the next burn's program is due
  | "FIRST" // A targeting program is working out its first solution
  | "WAIT" // Taking marks before asking for the final solution
  | "FINAL"
  | "READ" // Reading the solution
  | "ARM" // P41, waiting for V99
  | "BURN"
  | "BRAKE"
  | "TRANSFER" // Out of P20, to turn the roof to Columbia
  | "DOCK"
  | "DONE"
  | "STUCK"; // Nothing more in the checklist

const AFTER_LANDING_SEC = 8;
/** P12 is keyed this long before liftoff at the earliest (s), and this late at the latest. */
const LOAD_P12_LEAD_SEC = 1_200;
const LATEST_LOAD_SEC = 90;
const RADAR_WARMUP_SEC = 10;
/** With the countdown on display, PROCEED is due from here on even if V99 has been typed over (s). */
const PROCEED_DUE_SEC = 9;
/** Without a noted ignition time, the crew trusts the count only after watching it this long (s). */
const UNKNOWN_COUNT_SEC = 10;
/** No ignition this long after the PAD's liftoff time means that there will be none (s). */
const LIFTOFF_OVERDUE_SEC = 15;

interface BurnStep {
  readonly burn: RendezvousBurn;
  readonly program: string;
  /** PROCEED for the final solution at this time to go (s). */
  readonly finalAtTgoSec: number;
}

const BURNS: readonly BurnStep[] = [
  { burn: "CSI", program: "32", finalAtTgoSec: 420 },
  { burn: "CDH", program: "33", finalAtTgoSec: 300 },
  { burn: "TPI", program: "34", finalAtTgoSec: 420 },
  { burn: "MCC1", program: "35", finalAtTgoSec: 200 },
  { burn: "MCC2", program: "35", finalAtTgoSec: 200 },
];
/** When each targeting program is selected, before (-) the PAD's or the last burn's time (s). */
const SELECT = { CSI: -900, CDH_AFTER_CSI: 600, TPI: -900, MCC1: 600, MCC2: 1_500 } as const;
/** The longest a solution can take before the crew gives up on it (s). */
const SOLUTION_LIMIT_SEC = 400;
/** Time before ignition that still allows for a new solution, and for reading and loading it (s). */
const NEW_ANSWER_SEC = 150;
/** Corrections smaller than this are left alone (0.1 m/s). */
const SMALLEST_BURN_TENTHS = 2;
const BRAKING_RANGE_M = 9_500;
/** How long the crew waits before giving up: on a display that does not come, for one (s). */
const DISPLAY_LIMIT_SEC = 60;
const DISPLAY_RETRY_SEC = 15;
const WAIT_LIMIT_SEC = 4_000;
const BURN_LIMIT_SEC = 300;
const NO_RADAR_LIMIT_SEC = 120;
const APPROACH_LIMIT_SEC = 3_600;
const BRAKING_LIMIT_SEC = 3_600;
const DOCKING_LIMIT_SEC = 1_800;
const TYPING_TRIES = 3;

const BEFORE_LIFTOFF: readonly Task[] = ["SURFACE", "LOADED", "COUNTDOWN"];

function reading({ sign, digits }: DskyRegisterDisplay): number | null {
  if (!/^\d{5}$/.test(digits)) return null;
  return (sign === "-" ? -1 : 1) * Number(digits);
}

const alarmText = (code: number | null): string =>
  code === null ? "" : ` with alarm ${code.toString(8).padStart(5, "0")}`;

export class AscentCrew {
  readonly #keyboard = new AutomatedCrew([]);
  readonly #pilot = new BrakingPilot();
  #task: Task = "SURFACE";
  /** When this task began, or the last key for it was pressed. */
  #sinceSec = 0;
  #burn = 0;
  /** Ignition times the crew has seen the computer count to. */
  readonly #ignition = new Map<RendezvousBurn, number>();
  #lit = false;
  /** Velocity the burn in hand is to give (0.1 m/s), as `N81` showed it. */
  #sizeTenths: number | null = null;
  #firstToGo = 0;
  #lastVg: { readonly value: number; readonly sinceSec: number } | null = null;
  #selectSec: number | null = null;
  /** The procedure in hand, and how many of its keys have gone in. */
  #typing: { readonly keys: readonly DskyKey[]; pressed: number; tries: number } | null = null;
  /** Back from `MANUAL`, and still to look at what has changed. */
  #resuming = false;
  #tries = 0;
  #noRadarSinceSec: number | null = null;
  #missedPad = false;
  /** Asked for the computer, the crew has keyed P00. */
  #freeing = false;

  constructor(
    private readonly report: CrewReport,
    /** Liftoff in the flight plan, by which a PAD has to have come (s). */
    private readonly plannedLiftoffSec: number
  ) {}

  public get task(): Task {
    return this.#task;
  }

  /** The burn being prepared or flown. */
  public get burn(): RendezvousBurn | null {
    return BURNS[this.#burn]?.burn ?? null;
  }

  public takeOver(nowSec: number, situation: AscentSituation): void {
    this.#keyboard.resetDynamic(nowSec);
    this.#ignition.clear();
    this.#selectSec = null;
    this.#lit = false;
    this.#burn = 0;
    this.#sizeTenths = null;
    this.#typing = null;
    this.#resuming = false;
    this.#noRadarSinceSec = null;
    this.#missedPad = false;
    this.#freeing = false;
    if (situation === "LANDED") {
      this.#begin("SURFACE", nowSec);
    } else if (situation === "COUNTDOWN") {
      this.#begin("LOADED", nowSec);
    } else if (situation === "BRAKING") {
      this.#burn = BURNS.length;
      this.#begin("TRACK", nowSec);
    } else {
      this.#burn = BURNS.findIndex(({ burn }) => burn === situation.next);
      this.#selectSec = nowSec + 5;
      this.#begin("TRACK", nowSec);
    }
  }

  /** Back from `MANUAL`: look at the DSKY and the switches first, then carry on from there. */
  public resume(nowSec: number): void {
    this.#keyboard.resumeDynamic(nowSec);
    this.#sinceSec = nowSec;
    this.#noRadarSinceSec = null;
    this.#resuming = true;
  }

  /**
   * How long nothing is left for the crew to do or watch closely (s). `null` when they are waiting
   * for something without a set time.
   */
  public quietForSec(cabin: AscentCabin): number | null {
    const now = cabin.missionTimeSec;
    if (this.#keyboard.isTyping(now)) return 0;
    switch (this.#task) {
      case "SURFACE":
        if (cabin.pad && cabin.uplink !== "LOADED") return null;
        if (!cabin.pad && this.#missedPad) return null;
        return Math.max(
          0,
          cabin.pad
            ? cabin.pad.liftoffSec - LOAD_P12_LEAD_SEC - now
            : this.plannedLiftoffSec - LATEST_LOAD_SEC - now
        );
      case "COUNTDOWN":
        return Math.max(0, (this.#countdown(cabin) ?? 0) - 25);
      case "TRACK":
        return Math.max(0, (this.#nextSelection(cabin) ?? now + 60) - now);
      case "FIRST":
      case "FINAL":
        return 60;
      case "WAIT":
        return Math.max(0, (this.#countdown(cabin) ?? 0) - BURNS[this.#burn].finalAtTgoSec);
      case "ARM":
        return Math.max(0, (this.#countdown(cabin) ?? 0) - 25);
      default:
        return 0;
    }
  }

  public step(cabin: AscentCabin): CrewAction[] {
    const now = cabin.missionTimeSec;
    const actions: CrewAction[] = [];
    if (this.#resuming) {
      this.#resuming = false;
      this.#pickUp(cabin, actions);
    }
    if (this.#pilot.task !== "REST") actions.push(...this.#pilot.step(now, cabin));
    // Waiting times count from the last key
    if (this.#keyboard.isTyping(now, 0)) this.#sinceSec = now;
    else if (this.#typing) this.#typeAgain(cabin);
    else this.#work(cabin, actions);
    const keyed = this.#keyboard.step({ missionTimeSec: now, progLampLit: cabin.dsky.lamps.prog });
    for (const action of keyed) this.#count(action);
    actions.push(...keyed);
    return actions;
  }

  #count(action: CrewAction): void {
    const typing = this.#typing;
    if (!typing || action.type !== "DSKY_KEY" || action.key !== typing.keys[typing.pressed]) return;
    typing.pressed++;
    if (typing.pressed === typing.keys.length) this.#typing = null;
  }

  /** `MANUAL` or an alarm cut a procedure short: key it again, but never a second PROCEED. */
  #typeAgain({ missionTimeSec: now, dsky }: AscentCabin): void {
    const { keys, pressed, tries } = this.#typing!;
    this.#typing = null;
    if (tries >= TYPING_TRIES) return; // Each task has its own time limit
    // Selecting a program again would start it again
    const chosen = keys.slice(0, 4).join() === "VERB,3,7,ENTR" ? keys.slice(4, 6).join("") : null;
    const left =
      keys[0] === "PRO" && pressed > 0
        ? keys.slice(1)
        : chosen === dsky.prog && pressed > 6
          ? keys.slice(7)
          : keys;
    this.#type(now, `again-${now}`, left);
    this.#typing!.tries = tries + 1;
  }

  /** Find the place in the checklist that fits what the cabin shows now. */
  #pickUp(cabin: AscentCabin, actions: CrewAction[]): void {
    const { missionTimeSec: now, dsky, landed } = cabin;
    if (this.#task === "DONE") return;
    if (cabin.captured) return this.#finish(cabin, actions);
    if (landed) return this.#pickUpOnTheMoon(cabin);
    if (BEFORE_LIFTOFF.includes(this.#task)) {
      this.#typing = null;
      this.#begin("ASCENT", now);
    }
    if (this.#task === "ASCENT") {
      this.#lit = true;
      if (dsky.noun !== "76" && !this.#typing) this.#type(now, "n76", MONITOR_N76_KEYS);
      return;
    }
    if (this.#task === "INSERTED") return;
    if (!cabin.radarOn) actions.push({ type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" });

    switch (this.#task) {
      case "BRAKE":
      case "TRANSFER":
      case "DOCK":
        this.#typing = null;
        if (this.#task !== "BRAKE" && cabin.sight) {
          if (dsky.prog !== "00") this.#type(now, "dock-p00", SELECT_P00_KEYS);
          return this.#begin("TRANSFER", now);
        }
        // P20 points Eagle at Columbia again
        if (dsky.prog !== "20") {
          this.#type(now, "brake-p20", [...SELECT_P20_KEYS, ...MONITOR_N54_KEYS]);
        }
        this.#pilot.takeOver();
        return this.#begin("BRAKE", now);
      case "STUCK":
        return this.#track(now);
      default:
        return this.#pickUpBurn(cabin);
    }
  }

  #pickUpOnTheMoon({ missionTimeSec: now, dsky, pad }: AscentCabin): void {
    const counting = this.#task === "COUNTDOWN" || this.#task === "ASCENT";
    const loaded = this.#task === "LOADED" && !this.#typing;
    if (this.#task === "STUCK" && !(pad && now < pad.liftoffSec - LATEST_LOAD_SEC)) return;
    this.#typing = null;
    if (dsky.prog === "12" && (counting || loaded)) {
      this.#begin(counting ? "COUNTDOWN" : "LOADED", now);
      if (dsky.noun !== "74" && dsky.verb !== "99") this.#type(now, "n74", MONITOR_N74_KEYS);
      return;
    }
    this.#freeing = false;
    // Load P12 from the start, if there is time
    this.#begin("SURFACE", now);
  }

  #pickUpBurn(cabin: AscentCabin): void {
    const { missionTimeSec: now, dsky } = cabin;
    const { prog, noun } = dsky;
    const step = BURNS.at(this.#burn);
    const task = this.#task;
    if (step && prog === "41") {
      const asking = dsky.verb === "99" && dsky.verbNounFlash;
      this.#typing = null;
      this.#lastVg = null;
      this.#firstToGo = now + 3;
      this.#begin(task === "BURN" && !asking ? "BURN" : "ARM", now);
      if (noun !== "74" && !asking) this.#type(now, "n74", MONITOR_N74_KEYS);
      return;
    }
    if (!step || task === "TRACK") {
      if (step && prog === step.program) return this.#selectAgain(now);
      if (prog !== "20" && !this.#typing) this.#track(now);
      return;
    }
    if (task === "ARM" && prog === step.program && this.#typing) return; // P41 is keyed again
    if (task === "ARM" || task === "BURN") {
      return this.#skip(cabin, `P41 was left before it was done. The computer shows P${prog}.`);
    }
    if (prog !== step.program) return this.#selectAgain(now);
    switch (task) {
      case "WAIT":
        if (noun !== "74") this.#type(now, "n74", MONITOR_N74_KEYS);
        return;
      case "READ": {
        // Somebody may have asked for another answer, which N81 does not tell: ask again if there is
        // time, so that what is read and flown is known to be complete
        const ignitionSec = this.#ignition.get(step.burn);
        if (ignitionSec !== undefined && ignitionSec - now > NEW_ANSWER_SEC) {
          this.#typing = null;
          if (noun !== "74") this.#type(now, "n74", MONITOR_N74_KEYS);
          return this.#begin("WAIT", now);
        }
        if (noun !== "81" && !this.#typing) this.#type(now, "n81", MONITOR_N81_KEYS);
        return;
      }
      case "FINAL":
        if (!this.#typing) {
          if (noun !== "74") this.#selectAgain(now);
          return;
        }
        // PROCEED never went in
        this.#typing = null;
        return this.#begin("WAIT", now);
      default:
        if (this.#typing || noun !== "74") this.#selectAgain(now);
    }
  }

  /** By way of P20, so that the computer starts its solution afresh. */
  #selectAgain(now: number): void {
    this.#selectSec = now;
    this.#track(now);
  }

  /** `PROCEED` is wanted: `V99` flashes, or the count is nearly down with something else on top. */
  #proceedDue(cabin: AscentCabin, elapsed: number): boolean {
    const { dsky } = cabin;
    if (dsky.verb === "99" && dsky.verbNounFlash) return true;
    const toGo = elapsed > 3 ? this.#countdown(cabin) : null;
    return toGo !== null && toGo < PROCEED_DUE_SEC && this.#isNearIgnition(cabin, elapsed);
  }

  /**
   * Ignition is close by the crew's own notes. The registers can still hold the last noun's numbers,
   * which look like the end of a count when a correction is small.
   */
  #isNearIgnition({ pad, landed, missionTimeSec: now }: AscentCabin, elapsed: number): boolean {
    const burn = this.burn;
    const dueSec = landed ? pad?.liftoffSec : burn && this.#ignition.get(burn);
    return dueSec == null ? elapsed > UNKNOWN_COUNT_SEC : now > dueSec - PROCEED_DUE_SEC - 5;
  }

  /** Let go of an ENGINE STOP that someone pressed: with it in, nothing would burn. */
  #releaseStop({ engineStop }: AscentCabin, actions: CrewAction[]): void {
    if (engineStop) actions.push({ type: "ENGINE_STOP", pressed: false });
  }

  #work(cabin: AscentCabin, actions: CrewAction[]): void {
    const { missionTimeSec: now, dsky } = cabin;
    const elapsed = now - this.#sinceSec;
    const program = dsky.prog;

    switch (this.#task) {
      case "SURFACE": {
        if (elapsed < AFTER_LANDING_SEC) return;
        // The computer leaves P68 only once it has been told of the landing
        if (program !== "00") {
          if (this.#tries++ < 5) {
            return this.#type(now, "p00", [...SELECT_P68_KEYS, ...SELECT_P00_KEYS]);
          }
          this.report(
            "warn",
            "NO LIFTOFF — COMPUTER NOT IN P00",
            `The crew keyed P68 and P00 five times. The DSKY still shows P${program}.`
          );
          return this.#begin("STUCK", now);
        }
        const { pad } = cabin;
        if (!pad) {
          if (this.#missedPad || now < this.plannedLiftoffSec - LATEST_LOAD_SEC) return;
          this.#missedPad = true;
          return this.report(
            "warn",
            "NO LIFTOFF — NO PAD RECEIVED",
            "The planned liftoff time has come without a liftoff time or insertion target from Mission Control. Eagle stays on the Moon."
          );
        }
        if (cabin.uplink === "TOO_LATE") {
          this.report(
            "warn",
            "NO LIFTOFF — COMPUTER WITHOUT COLUMBIA'S STATE VECTOR",
            "P12 cannot aim for Columbia's orbit without it. Eagle stays on the Moon."
          );
          return this.#begin("STUCK", now);
        }
        if (cabin.uplink === "NOT_FREE") {
          if (this.#freeing && elapsed < DISPLAY_RETRY_SEC) return;
          this.#freeing = true;
          return this.#type(now, "uplink-p00", ["KEY_REL", ...SELECT_P00_KEYS]);
        }
        this.#freeing = false;
        if (now < pad.liftoffSec - LOAD_P12_LEAD_SEC) return;
        if (cabin.uplink !== "LOADED" && now <= pad.liftoffSec - LATEST_LOAD_SEC) return;
        if (now > pad.liftoffSec - LATEST_LOAD_SEC) {
          this.report(
            "warn",
            "NO LIFTOFF — TOO LATE TO LOAD P12",
            "Less than a minute and a half is left until the PAD's liftoff time."
          );
          return this.#begin("STUCK", now);
        }
        this.#type(now, "p12", ascentPadKeys(pad));
        return this.#begin("LOADED", now);
      }

      case "LOADED": {
        if (elapsed < 5) return;
        if (program !== "12") return this.#stopped(cabin, "P12");
        const toGo = this.#countdown(cabin);
        if (toGo === null) {
          if (elapsed < 15) return;
          this.report(
            "warn",
            "NO LIFTOFF — P12 IS NOT COUNTING",
            "V16 N74 shows no time to go: the computer lacks the landing site, Columbia's state vector, the liftoff time or the insertion speeds."
          );
          return this.#begin("STUCK", now);
        }
        if (cabin.pad && Math.abs(toGo - (cabin.pad.liftoffSec - now)) > 5) {
          this.report(
            "warn",
            "NO LIFTOFF — P12 COUNTS TO THE WRONG TIME",
            `V16 N74 shows ${toGo} s to go; the PAD gives ${Math.round(cabin.pad.liftoffSec - now)} s.`
          );
          return this.#begin("STUCK", now);
        }
        return this.#begin("COUNTDOWN", now);
      }

      case "COUNTDOWN":
        if (program !== "12") return this.#stopped(cabin, "P12");
        if (this.#proceedDue(cabin, elapsed)) {
          this.#releaseStop(cabin, actions);
          actions.push({ type: "OPERATE_SWITCH", switch: "LM_ABORT_STAGE_SEP" });
          actions.push({ type: "OPERATE_SWITCH", switch: "LM_ENGINE_ARM_ASCENT" });
          this.#type(now, "p12-pro", [...PROCEED_KEYS, ...MONITOR_N76_KEYS]);
          return this.#begin("ASCENT", now);
        }
        if (cabin.pad && now > cabin.pad.liftoffSec + LIFTOFF_OVERDUE_SEC) {
          this.report(
            "warn",
            "NO LIFTOFF — V99 NEVER CAME",
            "The PAD's liftoff time has passed and the computer has not asked for PROCEED."
          );
          this.#begin("STUCK", now);
        }
        return;

      case "ASCENT":
        if (cabin.engineRunning) {
          this.#lit = true;
          this.#sinceSec = now;
          return;
        }
        if (this.#lit && elapsed > 6) return this.#begin("INSERTED", now);
        if (!this.#lit && elapsed > 20) {
          this.report(
            "warn",
            "ASCENT ENGINE DID NOT LIGHT",
            `Proceed was pressed, but the chamber pressure never rose. The computer shows P${program}.`
          );
          this.#begin("STUCK", now);
        }
        return;

      case "INSERTED":
        if (!cabin.radarOn) {
          actions.push({ type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" });
          return;
        }
        if (elapsed < RADAR_WARMUP_SEC) return;
        return this.#track(now);

      case "TRACK": {
        if (this.#burn >= BURNS.length) {
          if (this.#lostRadar(cabin, actions)) return;
          if (cabin.tape && cabin.tape.rangeM < BRAKING_RANGE_M) {
            this.#pilot.takeOver();
            return this.#begin("BRAKE", now);
          }
          if (elapsed < APPROACH_LIMIT_SEC) return;
          return this.#giveUp(
            now,
            actions,
            "RENDEZVOUS FAILED — COLUMBIA NOT REACHED",
            `An hour after the last correction the range is still ${cabin.tape ? `${(cabin.tape.rangeM / 1_000).toFixed(0)} km` : "unknown"}.`
          );
        }
        const selectSec = this.#nextSelection(cabin);
        if (selectSec === null || now < selectSec) return;
        this.#selectSec = null;
        this.#type(now, `p${BURNS[this.#burn].program}-${this.#burn}`, this.#selection(cabin));
        return this.#begin("FIRST", now);
      }

      case "FIRST":
        if (elapsed < 2) return;
        if (program !== BURNS[this.#burn].program) return this.#skip(cabin);
        if (dsky.verbNounFlash) {
          return this.#begin("WAIT", now);
        }
        if (elapsed > SOLUTION_LIMIT_SEC) this.#skip(cabin, this.#noSolution());
        return;

      case "WAIT": {
        const toGo = this.#countdown(cabin);
        if (program !== BURNS[this.#burn].program) return this.#skip(cabin);
        if (toGo === null) {
          return this.#awaitDisplay(cabin, elapsed, "74", "The time to go did not come up.");
        }
        if (elapsed > WAIT_LIMIT_SEC) {
          return this.#skip(cabin, "The countdown did not run down.");
        }
        if (toGo > BURNS[this.#burn].finalAtTgoSec) return;
        this.#type(now, `final-${this.#burn}`, PROCEED_KEYS);
        return this.#begin("FINAL", now);
      }

      case "FINAL": {
        if (elapsed < 1.5) return;
        if (program !== BURNS[this.#burn].program) return this.#skip(cabin);
        if (dsky.verbNounFlash) {
          const toGo = this.#countdown(cabin);
          if (toGo === null) {
            return this.#awaitDisplay(cabin, elapsed, "74", "The time to go did not come up.");
          }
          this.#ignition.set(BURNS[this.#burn].burn, now + toGo);
          this.#type(now, `n81-${this.#burn}`, MONITOR_N81_KEYS);
          return this.#begin("READ", now);
        }
        if (elapsed > SOLUTION_LIMIT_SEC) this.#skip(cabin, this.#noSolution());
        return;
      }

      case "READ": {
        if (elapsed < 3) return;
        const parts = [dsky.r1, dsky.r2, dsky.r3].map(reading);
        if (program !== BURNS[this.#burn].program) return this.#skip(cabin);
        if (dsky.noun !== "81" || parts.some((x) => x === null)) {
          return this.#awaitDisplay(cabin, elapsed, "81", "The solution did not come up in N81.");
        }
        const size = Math.hypot(...parts.map((x) => x ?? 0));
        const { burn } = BURNS[this.#burn];
        if (size < SMALLEST_BURN_TENTHS) {
          this.report("info", `${burn} NOT NEEDED`, "The computer's correction is under 0.2 m/s.");
          this.#burn++;
          return this.#track(now);
        }
        this.report(
          "info",
          `${burn} SOLUTION`,
          `The LGC's own answer: ${parts.map((x) => ((x ?? 0) / 10).toFixed(1)).join(", ")} m/s forward, right and down.`
        );
        this.#sizeTenths = size;
        this.#type(now, `p41-${this.#burn}`, [...SELECT_P41_KEYS, ...MONITOR_N74_KEYS]);
        return this.#begin("ARM", now);
      }

      case "ARM":
        if (elapsed > 3 && program !== "41") return this.#skip(cabin);
        if (program !== "41") return;
        if (this.#proceedDue(cabin, elapsed)) {
          this.#releaseStop(cabin, actions);
          this.#type(now, `burn-${this.#burn}`, [...PROCEED_KEYS, ...MONITOR_N74_KEYS]);
          this.#lastVg = null;
          this.#firstToGo = now + 14;
          return this.#begin("BURN", now);
        }
        // Someone else pressed PROCEED: the count stands at zero
        if (
          elapsed > 5 &&
          dsky.noun === "74" &&
          reading(dsky.r1) === 0 &&
          this.#isNearIgnition(cabin, elapsed)
        ) {
          this.#lastVg = null;
          this.#firstToGo = now;
          return this.#begin("BURN", now);
        }
        if (elapsed > WAIT_LIMIT_SEC) this.#skip(cabin, "V99 never came up.");
        return;

      case "BURN": {
        if (program !== "41") return this.#skip(cabin);
        const toGain = dsky.noun === "74" ? reading(dsky.r2) : null;
        if (toGain === null) {
          return this.#awaitDisplay(cabin, elapsed, "74", "The velocity to gain did not come up.");
        }
        if (now < this.#firstToGo) return;
        if (this.#lastVg?.value !== toGain) this.#lastVg = { value: toGain, sinceSec: now };
        // Steady for this long, the computer has stopped trimming
        if (now - this.#lastVg.sinceSec < 10 && elapsed < BURN_LIMIT_SEC) return;
        this.#judge(cabin, toGain);
        this.#burn++;
        return this.#track(now);
      }

      case "BRAKE":
        if (cabin.captured) return this.#finish(cabin, actions);
        if (this.#pilot.stoppedNear(cabin)) {
          actions.push(...this.#pilot.standDown());
          this.#type(now, "dock-p00", SELECT_P00_KEYS);
          return this.#begin("TRANSFER", now);
        }
        if (this.#lostRadar(cabin, actions) || elapsed < BRAKING_LIMIT_SEC) return;
        return this.#giveUp(
          now,
          actions,
          "BRAKING GIVEN UP",
          "After an hour Eagle has still not stopped beside Columbia."
        );

      case "TRANSFER":
        if (elapsed < 1) return;
        actions.push({ type: "SET_CONTROL_MODE", mode: "PGNS_ATT_HOLD" });
        this.#pilot.startDocking();
        return this.#begin("DOCK", now);

      case "DOCK":
        if (cabin.captured) return this.#finish(cabin, actions);
        if (elapsed < DOCKING_LIMIT_SEC) return;
        return this.#giveUp(
          now,
          actions,
          "DOCKING GIVEN UP",
          "After half an hour beside Columbia the latches have not taken."
        );

      default:
        return;
    }
  }

  #finish({ missionTimeSec, radarOn }: AscentCabin, actions: CrewAction[]): void {
    this.#typing = null;
    actions.push(...this.#pilot.standDown());
    if (radarOn) actions.push({ type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" });
    this.#begin("DONE", missionTimeSec);
  }

  /** What became of a burn, by the computer's account of what is left of it. */
  #judge({ engineStop }: AscentCabin, leftTenths: number): void {
    const { burn } = BURNS[this.#burn];
    const size = this.#sizeTenths;
    const left = (leftTenths / 10).toFixed(1);
    const why = engineStop ? " ENGINE STOP is pressed." : "";
    if (size !== null && leftTenths >= 0.9 * size) {
      const detail = `The accelerometers felt no push: ${left} m/s still to gain.${why}`;
      this.report("warn", `${burn} NOT FLOWN`, detail);
    } else if (leftTenths > Math.max(3, 0.05 * (size ?? 0))) {
      this.report("warn", `${burn} STOPPED SHORT`, `${left} m/s still to gain.${why}`);
    } else this.report("info", `${burn} COMPLETE`, `${left} m/s left to gain.`);
  }

  /** A number the crew needs is not on the DSKY: call it up again, and in the end do without. */
  #awaitDisplay(cabin: AscentCabin, elapsed: number, noun: "74" | "81", missing: string): void {
    if (elapsed < DISPLAY_RETRY_SEC) return;
    if (this.#tries++ < DISPLAY_LIMIT_SEC / DISPLAY_RETRY_SEC) {
      const keys = noun === "74" ? MONITOR_N74_KEYS : MONITOR_N81_KEYS;
      return this.#type(cabin.missionTimeSec, `n${noun}`, keys);
    }
    this.#skip(cabin, missing);
  }

  /** Without the radar there is nothing to brake by. */
  #lostRadar({ tape, missionTimeSec: now }: AscentCabin, actions: CrewAction[]): boolean {
    if (tape) this.#noRadarSinceSec = null;
    else this.#noRadarSinceSec ??= now;
    if (this.#noRadarSinceSec === null || now - this.#noRadarSinceSec < NO_RADAR_LIMIT_SEC) {
      return false;
    }
    this.#giveUp(
      now,
      actions,
      "RENDEZVOUS GIVEN UP — NO RADAR",
      "The tape meters have been dead for two minutes. The crew cannot brake without range and range rate."
    );
    return true;
  }

  #giveUp(now: number, actions: CrewAction[], title: string, detail: string): void {
    actions.push(...this.#pilot.standDown());
    this.report("warn", title, detail);
    this.#begin("STUCK", now);
  }

  /** `V16 N74`: whole seconds to go, or `null` when the computer shows none. */
  #countdown({ dsky }: AscentCabin): number | null {
    if (dsky.noun !== "74") return null;
    const value = reading(dsky.r1);
    return value === null || value === 0 ? null : value;
  }

  /** When to select the next burn's program. */
  #nextSelection({ pad }: AscentCabin): number | null {
    if (this.#selectSec !== null) return this.#selectSec;
    const csi = this.#ignition.get("CSI") ?? pad?.csiSec;
    const tpi = this.#ignition.get("TPI") ?? pad?.tpiSec;
    if (csi === undefined || tpi === undefined) return null;
    switch (this.burn) {
      case "CSI":
        return csi + SELECT.CSI;
      case "CDH":
        return csi + SELECT.CDH_AFTER_CSI;
      case "TPI":
        return tpi + SELECT.TPI;
      case "MCC1":
        return tpi + SELECT.MCC1;
      case "MCC2":
        return tpi + SELECT.MCC2;
      default:
        return null;
    }
  }

  #selection({ pad }: AscentCabin): readonly DskyKey[] {
    switch (this.burn) {
      case "CSI":
        return pad ? coellipticKeys(pad) : [];
      case "CDH":
        return [...SELECT_P33_KEYS, ...MONITOR_N74_KEYS];
      case "TPI":
        return [...SELECT_P34_KEYS, ...MONITOR_N74_KEYS];
      default:
        return [...SELECT_P35_KEYS, ...MONITOR_N74_KEYS];
    }
  }

  #noSolution(): string {
    return `P${BURNS[this.#burn].program} gave no solution in ${SOLUTION_LIMIT_SEC} s.`;
  }

  /** The burn cannot be made: say why, and go on to the next. */
  #skip(cabin: AscentCabin, reason?: string): void {
    const { burn } = BURNS[this.#burn];
    const { dsky, missionTimeSec: now } = cabin;
    const detail =
      reason ??
      (dsky.prog === "00"
        ? `The computer dropped to P00${alarmText(dsky.alarmCode)}: it had no usable solution or no time left for it.`
        : `The computer went to P${dsky.prog}.`);
    this.report("warn", `${burn} NOT FLOWN`, detail);
    this.#burn++;
    this.#track(now);
  }

  #stopped({ dsky, missionTimeSec: now }: AscentCabin, program: string): void {
    this.report(
      "warn",
      "NO LIFTOFF",
      `The computer went from ${program} to P${dsky.prog}${alarmText(dsky.alarmCode)}.`
    );
    this.#begin("STUCK", now);
  }

  #track(now: number): void {
    this.#type(now, `p20-${this.#burn}`, [...SELECT_P20_KEYS, ...MONITOR_N54_KEYS]);
    this.#begin("TRACK", now);
  }

  #type(now: number, id: string, keys: readonly DskyKey[]): void {
    this.#keyboard.scheduleProcedure({ id, missionTimeSec: now, keys });
    this.#typing = { keys, pressed: 0, tries: 0 };
  }

  #begin(task: Task, now: number): void {
    this.#task = task;
    this.#sinceSec = now;
    this.#tries = 0;
  }
}
