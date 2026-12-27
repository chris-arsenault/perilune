/**
 * Rendezvous Radar interference.
 *
 * With its switch in SLEW, the radar's resolver electronics flooded the AGC with counter
 * increments, each stealing a memory cycle. This models only the theft. Whether the
 * software then runs out of room, and which alarm it raises, is up to the software.
 */

/**
 * Memory cycles stolen per second. The real theft was about 13,000 (15%), against software
 * that already used some 85% of the machine. This ROM uses about 35%, so the same loss of
 * margin takes a proportionally larger theft.
 */
export const RR_STEAL_MCT_PER_SEC = 66_000;

const HISTORICAL_BURSTS: readonly { startSec: number; durationSec: number }[] = [
  { startSec: 318.8, durationSec: 2.5 },
  { startSec: 551, durationSec: 2.5 },
];

const TEST_BURST_SEC = 2.5;

export class RendezvousRadarInterference {
  private burstRemainingSec = 0;
  private nextBurst = 0;

  public reset(missionTimeSec: number): void {
    this.burstRemainingSec = 0;
    this.nextBurst = HISTORICAL_BURSTS.filter((b) => b.startSec < missionTimeSec).length;
  }

  public isActive(): boolean {
    return this.burstRemainingSec > 0;
  }

  public startTestBurst(): void {
    this.burstRemainingSec = TEST_BURST_SEC;
  }

  /** Advance one tick and return the memory cycles stolen during it. */
  public step(missionTimeSec: number, dtSec: number, historicalBursts: boolean): number {
    const burst = HISTORICAL_BURSTS[this.nextBurst];
    if (burst && missionTimeSec >= burst.startSec) {
      this.nextBurst += 1;
      if (historicalBursts) this.burstRemainingSec = burst.durationSec;
    }
    if (this.burstRemainingSec <= 0) return 0;
    this.burstRemainingSec = Math.max(0, this.burstRemainingSec - dtSec);
    return Math.round(RR_STEAL_MCT_PER_SEC * dtSec);
  }
}
