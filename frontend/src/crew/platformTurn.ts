import type { DskyState, Vec3 } from "../contracts";

/** Time for a display just called up to settle, and between two looks at it (s). */
const LOOK_SEC = 2;
/** Closest that `N93` (0.01 deg) and a PAD (0.001 deg) can be told apart (deg). */
const SAME_DEG = 0.03;

/** The angles on `V16 N93`: what the last `V42` has torqued the platform through so far (deg). */
function readTorquedDeg({ verb, noun, r1, r2, r3 }: DskyState): Vec3 | null {
  if (verb !== "16" || noun !== "93") return null;
  const [x, y, z] = [r1, r2, r3].map(
    ({ sign, digits }) => (Number.parseInt(digits, 10) / 100) * (sign === "-" ? -1 : 1)
  );
  return [x, y, z].some(Number.isNaN) ? null : [x, y, z];
}

const same = (a: Vec3, b: Vec3): boolean => a.every((deg, i) => Math.abs(deg - b[i]) <= SAME_DEG);

/**
 * What the crew does next: call up `V16 N93`, key the turn, or nothing more, because the platform
 * has turned.
 */
export type PlatformTurnStep = "LOOK" | "TURN" | "TURNED";

/**
 * The crew turning the platform to a PAD, by what the DSKY shows them. They look at `N93` first,
 * so an alignment somebody has already made is not made twice, and again after each `V42`.
 */
export class PlatformTurn {
  private calledUp = false;
  private settledSec: number | null = null;
  private last: { readonly sec: number; readonly angles: Vec3 } | null = null;

  constructor(private readonly wantedDeg: Vec3) {}

  /** Look again from the start: somebody else may have had the keyboard, or the turn was keyed. */
  public lookAgain(): void {
    this.calledUp = false;
    this.settledSec = null;
    this.last = null;
  }

  /** `null` while the crew types, waits for the display or watches the platform move. */
  public step(nowSec: number, dsky: DskyState, typing: boolean): PlatformTurnStep | null {
    if (typing) return null;
    if (!this.calledUp) {
      this.lookAgain();
      this.calledUp = true;
      return "LOOK";
    }
    this.settledSec ??= nowSec;
    if (nowSec < this.settledSec + LOOK_SEC) return null;
    const angles = readTorquedDeg(dsky);
    if (!angles) {
      this.calledUp = false;
      return null;
    }
    if (this.last && nowSec < this.last.sec + LOOK_SEC) return null;
    const still = this.last !== null && same(angles, this.last.angles);
    this.last = { sec: nowSec, angles };
    if (!still) return null;
    return same(angles, this.wantedDeg) ? "TURNED" : "TURN";
  }
}
