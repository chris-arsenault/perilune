/** The crew's copy of the PADs read up to them. A later PAD replaces an earlier one. */

import type {
  AscentPad,
  BurnId,
  DescentPad,
  EntryPad,
  GroundMessage,
  ManeuverPad,
  UplinkProgress,
} from "../contracts";

export class PadBook {
  readonly #pads = new Map<BurnId, ManeuverPad>();
  readonly #ruledOut = new Set<BurnId>();
  readonly #notNeeded = new Set<BurnId>();
  #descent: DescentPad | null = null;
  #ascent: AscentPad | null = null;
  #entry: EntryPad | null = null;
  #uplink: UplinkProgress = "NONE";

  public copy(message: GroundMessage): void {
    if (message.kind === "MANEUVER_PAD") {
      this.#pads.set(message.burn, message);
      this.#ruledOut.delete(message.burn);
      this.#notNeeded.delete(message.burn);
    } else if (message.kind === "NO_BURN" || message.kind === "BURN_NOT_NEEDED") {
      this.#pads.delete(message.burn);
      this.#ruledOut.add(message.burn);
      if (message.kind === "BURN_NOT_NEEDED") this.#notNeeded.add(message.burn);
    } else if (message.kind === "DESCENT_PAD") {
      this.#descent = message;
    } else if (message.kind === "ASCENT_PAD") {
      this.#ascent = message;
    } else if (message.kind === "NO_DESCENT") {
      this.#descent = null;
    } else if (message.kind === "ENTRY_PAD") {
      this.#entry = message;
    } else if (message.kind === "LGC_UPLINK" || message.kind === "COLUMBIA_UPLINK") {
      this.#uplink = "AWAITED"; // The crew sees the UPLINK ACTY light
    } else if (message.kind === "UPLINK_REPORT") {
      this.#uplink = message.outcome;
    }
  }

  /** Another burn has changed the orbit the descent PAD was worked out for. */
  public dropDescent(): void {
    this.#descent = null;
    this.#uplink = "NONE";
  }

  /** How the data for Eagle's computer stand, as far as the crew has been told. */
  public get uplink(): UplinkProgress {
    return this.#uplink;
  }

  public get descent(): DescentPad | null {
    return this.#descent;
  }

  public get ascent(): AscentPad | null {
    return this.#ascent;
  }

  public pad(burn: BurnId): ManeuverPad | null {
    return this.#pads.get(burn) ?? null;
  }

  public entryPad(): EntryPad | null {
    return this.#entry;
  }

  /** Mission Control said the coast is good enough without this burn. */
  public isNotNeeded(burn: BurnId): boolean {
    return this.#notNeeded.has(burn);
  }

  /** Whether Mission Control has answered for this burn, with a PAD or without one. */
  public hasAnswer(burn: BurnId): boolean {
    return this.#pads.has(burn) || this.#ruledOut.has(burn);
  }
}
