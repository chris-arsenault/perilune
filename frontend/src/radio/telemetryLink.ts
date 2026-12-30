/** The radio path from the spacecraft to Earth, for what a flight computer says of itself. */

import type { Vec3 } from "../contracts";
import { getMoonStateEci, isOccultedByMoon, vecNorm } from "../physics";
import { SPEED_OF_LIGHT_MPS } from "./radioLink";

/** Reports are heard one light time after they were sent. None gets through the Moon. */
export class TelemetryLink<T> {
  #onTheWay: { readonly report: T; readonly heardSec: number }[] = [];
  #heard: T | null = null;

  public transmit(report: T, nowSec: number, posEciM: Vec3): void {
    if (isOccultedByMoon(posEciM, getMoonStateEci(nowSec).positionEciM)) return;
    this.#onTheWay.push({ report, heardSec: nowSec + vecNorm(posEciM) / SPEED_OF_LIGHT_MPS });
  }

  /** The last report to have reached the ground by `nowSec`. */
  public latest(nowSec: number): T | null {
    while (this.#onTheWay.length > 0 && this.#onTheWay[0].heardSec <= nowSec) {
      this.#heard = this.#onTheWay.shift()!.report;
    }
    return this.#heard;
  }
}
