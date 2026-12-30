/** Watches a DSKY for somebody asking for a program, `V37E nnE`, to see whether it starts. */

import type { DskyKey } from "../contracts";

/** Time a computer has to start the program (s). */
const START_SEC = 2;

export class ProgramRequest {
  #typed = "";
  #askedSec: number | null = null;

  constructor(private readonly program: number) {}

  public press(key: DskyKey, nowSec: number): void {
    if (key === "VERB") this.#typed = "V";
    else if (key === "ENTR") this.#typed += "E";
    else if (key === "CLR") this.#typed = this.#typed.replace(/\d+$/, "");
    else if (/^\d$/.test(key)) this.#typed += key;
    else this.#typed = "";
    if (this.#typed === `V37E${this.program}E`) this.#askedSec = nowSec;
  }

  /** True once, when the program was asked for and has not started. */
  public hasFailed(isRunning: boolean, nowSec: number): boolean {
    if (this.#askedSec === null) return false;
    if (isRunning) this.#askedSec = null;
    if (this.#askedSec === null || nowSec < this.#askedSec + START_SEC) return false;
    this.#askedSec = null;
    return true;
  }
}
