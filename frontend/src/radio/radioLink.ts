/**
 * The radio path from Earth to the spacecraft: the only way anything Mission Control knows can
 * reach the crew or a flight computer.
 *
 * A message arrives one light time after it was sent, and never while the Moon is in the way.
 * Mission Control repeats a blocked message, so it arrives when the spacecraft comes back into
 * view.
 */

import type { GroundMessage, Vec3 } from "../contracts";
import { getMoonStateEci, isOccultedByMoon, vecNorm } from "../physics";

export const SPEED_OF_LIGHT_MPS = 299_792_458;

export interface ReceivedMessage {
  readonly message: GroundMessage;
  readonly sentSec: number;
}

export class RadioLink {
  #onTheWay: ReceivedMessage[] = [];

  public transmit(message: GroundMessage, sentSec: number): void {
    this.#onTheWay.push({ message, sentSec });
  }

  /** Take the messages that have reached a spacecraft at `posEciM` by `nowSec`, oldest first. */
  public receive(nowSec: number, posEciM: Vec3): ReceivedMessage[] {
    if (this.#onTheWay.length === 0) return [];
    if (isOccultedByMoon(posEciM, getMoonStateEci(nowSec).positionEciM)) return [];
    const lightTimeSec = vecNorm(posEciM) / SPEED_OF_LIGHT_MPS;
    const arrived = this.#onTheWay.filter((m) => nowSec - m.sentSec >= lightTimeSec);
    if (arrived.length > 0) {
      this.#onTheWay = this.#onTheWay.filter((m) => !arrived.includes(m));
    }
    return arrived;
  }
}
