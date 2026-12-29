/** How long the ship has to be steady before the first mark, and between the marks (s). */
const STEADY_SEC = 5;
const BETWEEN_MARKS_SEC = 15;
/** How long the crew waits for the ship to steady before they ask the CMC to hold it again (s). */
const RESTEADY_SEC = 60;

/** What the crew does next: have the CMC hold the ship still, or mark a star. */
export type PlatformTurnStep = "HOLD" | "FIRST_MARK" | "SECOND_MARK";

/**
 * The crew aligning the platform, as in P52: two star sightings from a steady ship tell them where
 * it points, whoever turned it last. They key the difference to the wanted alignment and sight
 * again. This class keeps the time; the sextant and the working are elsewhere.
 *
 * Whoever takes the ship back from somebody else starts a new one.
 */
export class PlatformTurn {
  private held = false;
  private waitUntilSec = -Infinity;
  private markSec: number | null = null;
  private marked = false;
  private keyed = false;

  /** The crew does not know yet where the platform points: they have keyed no turn from a sighting. */
  public get isFirstSighting(): boolean {
    return !this.keyed;
  }

  /** The turn has been keyed and takes `turnSec`. Sight again after it. */
  public turnKeyed(nowSec: number, turnSec: number): void {
    this.waitUntilSec = nowSec + turnSec;
    this.keyed = true;
    this.startMarks();
  }

  /** `null` while the crew types or waits. */
  public step(nowSec: number, steady: boolean, typing: boolean): PlatformTurnStep | null {
    if (typing || nowSec < this.waitUntilSec) return null;
    if (!this.held) {
      this.held = true;
      this.waitUntilSec = nowSec;
      return "HOLD";
    }
    if (!steady) {
      this.startMarks();
      if (nowSec > this.waitUntilSec + RESTEADY_SEC) this.held = false;
      return null;
    }
    this.markSec ??= nowSec + STEADY_SEC;
    if (nowSec < this.markSec) return null;
    if (this.marked) {
      this.startMarks();
      return "SECOND_MARK";
    }
    this.marked = true;
    this.markSec = nowSec + BETWEEN_MARKS_SEC;
    return "FIRST_MARK";
  }

  private startMarks(): void {
    this.markSec = null;
    this.marked = false;
  }
}
