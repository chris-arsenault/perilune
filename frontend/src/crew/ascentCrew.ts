/**
 * Armstrong and Aldrin from touchdown to docking, in `AUTO`.
 *
 * They see the clock, the PAD, the DSKY and the cabin's instruments. They key the programs,
 * throw the switches, press PROCEED for each engine start, and fly the braking and docking.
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
  /** The computer is taking words from the ground (`UPLINK ACTY`). */
  readonly uplinkActive: boolean;
  /** The ascent engine's chamber pressure gauge reads thrust. */
  readonly engineRunning: boolean;
  /** The probe has latched. */
  readonly captured: boolean;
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
  #firstToGo = 0;
  #lastVg: { readonly value: number; readonly sinceSec: number } | null = null;
  #selectSec: number | null = null;
  #radarOn = false;

  constructor(private readonly report: CrewReport) {}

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
    if (situation === "LANDED") {
      this.#radarOn = false;
      this.#begin("SURFACE", nowSec);
    } else if (situation === "COUNTDOWN") {
      this.#radarOn = false;
      this.#begin("LOADED", nowSec);
    } else if (situation === "BRAKING") {
      this.#radarOn = true;
      this.#burn = BURNS.length;
      this.#begin("TRACK", nowSec);
    } else {
      this.#radarOn = true;
      this.#burn = BURNS.findIndex(({ burn }) => burn === situation.next);
      this.#selectSec = nowSec + 5;
      this.#begin("TRACK", nowSec);
    }
  }

  /** Back from `MANUAL`: carry on with the checklist where it was left. */
  public resume(nowSec: number): void {
    this.#keyboard.resumeDynamic(nowSec);
    this.#sinceSec = nowSec;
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
        return cabin.pad && !cabin.uplinkActive
          ? Math.max(0, cabin.pad.liftoffSec - LOAD_P12_LEAD_SEC - now)
          : null;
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
    if (this.#pilot.task !== "REST") actions.push(...this.#pilot.step(now, cabin));
    // Waiting times count from the last key
    if (this.#keyboard.isTyping(now, 0)) this.#sinceSec = now;
    else this.#work(cabin, actions);
    actions.push(
      ...this.#keyboard.step({ missionTimeSec: now, progLampLit: cabin.dsky.lamps.prog })
    );
    return actions;
  }

  #work(cabin: AscentCabin, actions: CrewAction[]): void {
    const { missionTimeSec: now, dsky } = cabin;
    const elapsed = now - this.#sinceSec;
    const program = dsky.prog;
    const asking = dsky.verb === "99" && dsky.verbNounFlash;

    switch (this.#task) {
      case "SURFACE": {
        if (elapsed < AFTER_LANDING_SEC) return;
        // The computer leaves P68 only once it has been told of the landing
        if (program !== "00") {
          return this.#type(now, "p00", [...SELECT_P68_KEYS, ...SELECT_P00_KEYS]);
        }
        const { pad } = cabin;
        if (!pad || cabin.uplinkActive || now < pad.liftoffSec - LOAD_P12_LEAD_SEC) return;
        if (now > pad.liftoffSec - LATEST_LOAD_SEC) {
          this.report(
            "warn",
            "NO LIFTOFF — PAD TOO LATE",
            "The liftoff time came too late to load P12 for it."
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
        if (asking) {
          actions.push({ type: "OPERATE_SWITCH", switch: "LM_ABORT_STAGE_SEP" });
          actions.push({ type: "OPERATE_SWITCH", switch: "LM_ENGINE_ARM_ASCENT" });
          this.#type(now, "p12-pro", [...PROCEED_KEYS, ...MONITOR_N76_KEYS]);
          return this.#begin("ASCENT", now);
        }
        if (program !== "12") return this.#stopped(cabin, "P12");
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
        if (!this.#radarOn) {
          this.#radarOn = true;
          actions.push({ type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" });
          return;
        }
        if (elapsed < RADAR_WARMUP_SEC) return;
        return this.#track(now);

      case "TRACK": {
        if (this.#burn >= BURNS.length) {
          if (cabin.tape && cabin.tape.rangeM < BRAKING_RANGE_M) {
            this.#pilot.takeOver();
            this.#begin("BRAKE", now);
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
        if (elapsed > SOLUTION_LIMIT_SEC) this.#skip(cabin);
        return;

      case "WAIT": {
        const toGo = this.#countdown(cabin);
        if (program !== BURNS[this.#burn].program) return this.#skip(cabin);
        if (toGo === null || toGo > BURNS[this.#burn].finalAtTgoSec) return;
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
        if (elapsed > SOLUTION_LIMIT_SEC) this.#skip(cabin);
        return;
      }

      case "READ": {
        if (elapsed < 3) return;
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
        this.#type(now, `p41-${this.#burn}`, [...SELECT_P41_KEYS, ...MONITOR_N74_KEYS]);
        return this.#begin("ARM", now);
      }

      case "ARM":
        if (asking) {
          this.#type(now, `burn-${this.#burn}`, [...PROCEED_KEYS, ...MONITOR_N74_KEYS]);
          this.#lastVg = null;
          this.#firstToGo = now + 14;
          return this.#begin("BURN", now);
        }
        if (elapsed > 3 && program !== "41") this.#skip(cabin);
        return;

      case "BURN": {
        if (program !== "41") return this.#skip(cabin);
        const toGain = reading(dsky.r2);
        if (toGain === null || now < this.#firstToGo) return;
        if (this.#lastVg?.value !== toGain) this.#lastVg = { value: toGain, sinceSec: now };
        // Steady for this long, the computer has stopped trimming
        if (now - this.#lastVg.sinceSec < 10) return;
        const { burn } = BURNS[this.#burn];
        this.report("info", `${burn} COMPLETE`, `${(toGain / 10).toFixed(1)} m/s left to gain.`);
        this.#burn++;
        return this.#track(now);
      }

      case "BRAKE":
        if (cabin.captured) return this.#finish(now, actions);
        if (!this.#pilot.stoppedNear(cabin)) return;
        actions.push(...this.#pilot.standDown());
        this.#type(now, "dock-p00", SELECT_P00_KEYS);
        return this.#begin("TRANSFER", now);

      case "TRANSFER":
        if (elapsed < 1) return;
        actions.push({ type: "SET_CONTROL_MODE", mode: "PGNS_ATT_HOLD" });
        this.#pilot.startDocking();
        return this.#begin("DOCK", now);

      case "DOCK":
        if (cabin.captured) this.#finish(now, actions);
        return;

      default:
        return;
    }
  }

  #finish(now: number, actions: CrewAction[]): void {
    actions.push(...this.#pilot.standDown());
    actions.push({ type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" });
    this.#begin("DONE", now);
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

  /** The computer did not carry a burn through: say why, and go on to the next. */
  #skip(cabin: AscentCabin): void {
    const { burn, program } = BURNS[this.#burn];
    const { dsky, missionTimeSec: now } = cabin;
    const detail =
      dsky.prog === "00"
        ? `The computer dropped to P00${alarmText(dsky.alarmCode)}: it had no usable solution or no time left for it.`
        : `P${program} gave no solution in ${SOLUTION_LIMIT_SEC} s.`;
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
