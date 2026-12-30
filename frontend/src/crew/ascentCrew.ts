/**
 * Armstrong and Aldrin from touchdown to docking, in `AUTO`.
 *
 * A sequential checklist: pushes the DSKY buttons and cockpit switches on schedule, hands off
 * final braking and docking to `BrakingPilot`, and warns if `MANUAL -> AUTO` resumes out of
 * alignment with the expected program.
 */

import type { AscentPad, DskyKey, DskyRegisterDisplay, DskyState } from "../contracts";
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
  SELECT_P20_KEYS,
  SELECT_P33_KEYS,
  SELECT_P34_KEYS,
  SELECT_P35_KEYS,
  SELECT_P41_KEYS,
  SELECT_P68_KEYS,
} from "./procedures";

/** Everything the crew can see or read. */
export interface AscentCabin extends RendezvousView {
  readonly missionTimeSec: number;
  readonly dsky: DskyState;
  /** The PAD copied down, if one has come. */
  readonly pad: AscentPad | null;
  /** The UPLINK ACTY lamp is lit: data are still clocking into the LGC. */
  readonly uplinkBusy: boolean;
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
/** Corrections smaller than this are left alone (0.1 m/s). */
const SMALLEST_BURN_TENTHS = 2;
const BRAKING_RANGE_M = 9_500;
const BURN_LIMIT_SEC = 300;
const WAIT_LIMIT_SEC = 4_000;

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
  #resumed = false;
  #p00Keyed = false;
  #missedPad = false;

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
    this.#resumed = false;
    this.#p00Keyed = false;
    this.#missedPad = false;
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

  /** Back from `MANUAL`: warn on the next step if out of alignment, then continue forward. */
  public resume(nowSec: number): void {
    this.#keyboard.resumeDynamic(nowSec);
    this.#sinceSec = nowSec;
    this.#resumed = true;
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
        if (cabin.uplinkBusy) return 0;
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
    if (this.#resumed) {
      this.#resumed = false;
      this.#checkAlignment(cabin);
    }
    if (this.#pilot.task !== "REST") actions.push(...this.#pilot.step(now, cabin));
    if (this.#keyboard.isTyping(now, 0)) this.#sinceSec = now;
    else this.#work(cabin, actions);
    actions.push(
      ...this.#keyboard.step({ missionTimeSec: now, progLampLit: cabin.dsky.lamps.prog })
    );
    return actions;
  }

  #expectedProgram(): string | null {
    switch (this.#task) {
      case "SURFACE":
        return "00";
      case "LOADED":
      case "COUNTDOWN":
      case "ASCENT":
        return "12";
      case "TRACK":
      case "BRAKE":
        return "20";
      case "FIRST":
      case "WAIT":
      case "FINAL":
      case "READ":
        return BURNS[this.#burn]?.program ?? "20";
      case "ARM":
      case "BURN":
        return "41";
      case "TRANSFER":
      case "DOCK":
        return "00";
      default:
        return null;
    }
  }

  #checkAlignment(cabin: AscentCabin): void {
    const expected = this.#expectedProgram();
    const actual = cabin.dsky.prog;
    const progMismatch =
      expected !== null && actual !== expected && !(this.#task === "SURFACE" && actual === "68");
    const radarMissing =
      !cabin.landed &&
      !["ASCENT", "INSERTED", "DONE", "STUCK"].includes(this.#task) &&
      !cabin.radarOn;
    if (progMismatch || radarMissing) {
      const detail = progMismatch
        ? `Resumed AUTO in ${this.#task} with DSKY showing P${actual} (expected P${expected}). Continuing forward checklist.`
        : `Resumed AUTO in ${this.#task} with rendezvous radar off. Continuing forward checklist.`;
      this.report("warn", "AUTO RESUMED OUT OF ALIGNMENT", detail);
    }
  }

  #work(cabin: AscentCabin, actions: CrewAction[]): void {
    const { missionTimeSec: now, dsky } = cabin;
    const elapsed = now - this.#sinceSec;
    const program = dsky.prog;

    switch (this.#task) {
      case "SURFACE": {
        if (elapsed < AFTER_LANDING_SEC) return;
        if (program !== "00") {
          if (!this.#p00Keyed) {
            this.#p00Keyed = true;
            return this.#type(now, "p00", [...SELECT_P68_KEYS, ...SELECT_P00_KEYS]);
          }
          if (elapsed < 10) return;
          this.report(
            "warn",
            "NO LIFTOFF — COMPUTER NOT IN P00",
            `The crew keyed P68 and P00, but the DSKY still shows P${program}.`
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
        if (cabin.uplinkBusy || now < pad.liftoffSec - LOAD_P12_LEAD_SEC) return;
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
        if (dsky.verb === "99" && dsky.verbNounFlash) {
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
          if (cabin.tape && cabin.tape.rangeM < BRAKING_RANGE_M) {
            this.#pilot.takeOver();
            return this.#begin("BRAKE", now);
          }
          return;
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
        if (dsky.verbNounFlash) return this.#begin("WAIT", now);
        if (elapsed > SOLUTION_LIMIT_SEC) this.#skip(cabin, this.#noSolution());
        return;

      case "WAIT": {
        if (program !== BURNS[this.#burn].program) return this.#skip(cabin);
        const toGo = this.#countdown(cabin);
        if (toGo === null) {
          if (elapsed > WAIT_LIMIT_SEC) this.#skip(cabin, "The countdown did not run down.");
          return;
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
          if (toGo === null) return;
          this.#ignition.set(BURNS[this.#burn].burn, now + toGo);
          this.#type(now, `n81-${this.#burn}`, MONITOR_N81_KEYS);
          return this.#begin("READ", now);
        }
        if (elapsed > SOLUTION_LIMIT_SEC) this.#skip(cabin, this.#noSolution());
        return;
      }

      case "READ": {
        if (elapsed < 3) return;
        if (program !== BURNS[this.#burn].program) return this.#skip(cabin);
        const parts = [dsky.r1, dsky.r2, dsky.r3].map(reading);
        if (dsky.noun !== "81" || parts.some((x) => x === null)) return;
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
        if (dsky.verb === "99" && dsky.verbNounFlash) {
          this.#type(now, `burn-${this.#burn}`, [...PROCEED_KEYS, ...MONITOR_N74_KEYS]);
          this.#lastVg = null;
          this.#firstToGo = now + 14;
          return this.#begin("BURN", now);
        }
        if (elapsed > WAIT_LIMIT_SEC) this.#skip(cabin, "V99 never came up.");
        return;

      case "BURN": {
        if (program !== "41") return this.#skip(cabin);
        const toGain = dsky.noun === "74" ? reading(dsky.r2) : null;
        if (toGain === null || now < this.#firstToGo) return;
        if (this.#lastVg?.value !== toGain) this.#lastVg = { value: toGain, sinceSec: now };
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
        return;

      case "TRANSFER":
        if (elapsed < 1) return;
        actions.push({ type: "SET_CONTROL_MODE", mode: "PGNS_ATT_HOLD" });
        this.#pilot.startDocking();
        return this.#begin("DOCK", now);

      case "DOCK":
        if (cabin.captured) return this.#finish(cabin, actions);
        return;

      default:
        return;
    }
  }

  #finish({ missionTimeSec, radarOn }: AscentCabin, actions: CrewAction[]): void {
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
      this.report(
        "warn",
        `${burn} NOT FLOWN`,
        `The accelerometers felt no push: ${left} m/s still to gain.${why}`
      );
    } else if (leftTenths > Math.max(3, 0.05 * (size ?? 0))) {
      this.report("warn", `${burn} STOPPED SHORT`, `${left} m/s still to gain.${why}`);
    } else {
      this.report("info", `${burn} COMPLETE`, `${left} m/s left to gain.`);
    }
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
  }

  #begin(task: Task, now: number): void {
    this.#task = task;
    this.#sinceSec = now;
  }
}
