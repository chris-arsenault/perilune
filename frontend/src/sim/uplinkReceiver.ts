/**
 * Eagle's digital uplink receiver. Each message becomes the key codes that Mission Control's
 * computers sent, and they enter the LGC one at a time through `INLINK` and `UPRUPT`.
 */

import type { ColumbiaUplink, LgcUplink } from "../contracts";
import { encodeLandingSite, encodeStateVector, encodeUplink, UPLINK_BLOCKS } from "../fsw";

/** Time between key codes (s). */
const WORD_INTERVAL_SEC = 0.1;

export class UplinkReceiver {
  #words: number[] = [];
  #sinceWordSec = 0;

  public accept(message: LgcUplink | ColumbiaUplink): void {
    const { tSec, posM, velMps } = message.stateVector;
    if (message.kind === "COLUMBIA_UPLINK") {
      this.#words.push(
        ...encodeUplink(UPLINK_BLOCKS.COLUMBIA_STATE.id, encodeStateVector(tSec, posM, velMps))
      );
      return;
    }
    const { landingSite } = message;
    this.#words.push(
      ...encodeUplink(
        UPLINK_BLOCKS.LANDING_SITE.id,
        encodeLandingSite(landingSite.alignSec, landingSite.posM, landingSite.lmMassKg)
      ),
      ...encodeUplink(UPLINK_BLOCKS.STATE_VECTOR.id, encodeStateVector(tSec, posM, velMps))
    );
  }

  public get busy(): boolean {
    return this.#words.length > 0;
  }

  /** The word that arrives during this tick, if any. */
  public step(dtSec: number): number | null {
    if (!this.busy) return null;
    this.#sinceWordSec += dtSec;
    if (this.#sinceWordSec < WORD_INTERVAL_SEC - 1e-9) return null;
    this.#sinceWordSec = 0;
    return this.#words.shift() ?? null;
  }
}
