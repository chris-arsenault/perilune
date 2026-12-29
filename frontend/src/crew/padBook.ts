/** The crew's copy of the burns read up to them. A later PAD for a burn replaces an earlier one. */

import type { BurnId, DescentPad, GroundMessage, ManeuverPad } from "../contracts";

export class PadBook {
  readonly #pads = new Map<BurnId, ManeuverPad>();
  readonly #ruledOut = new Set<BurnId>();
  #descent: DescentPad | null = null;

  public copy(message: GroundMessage): void {
    if (message.kind === "MANEUVER_PAD") {
      this.#pads.set(message.burn, message);
      this.#ruledOut.delete(message.burn);
    } else if (message.kind === "NO_BURN") {
      this.#pads.delete(message.burn);
      this.#ruledOut.add(message.burn);
    } else if (message.kind === "DESCENT_PAD") {
      this.#descent = message;
    }
  }

  public get descent(): DescentPad | null {
    return this.#descent;
  }

  public pad(burn: BurnId): ManeuverPad | null {
    return this.#pads.get(burn) ?? null;
  }

  /** Whether Mission Control has answered for this burn, with a PAD or without one. */
  public hasAnswer(burn: BurnId): boolean {
    return this.#pads.has(burn) || this.#ruledOut.has(burn);
  }
}
