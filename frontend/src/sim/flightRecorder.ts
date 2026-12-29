/**
 * Shared read-only flight recorder for bounded mission event logs and
 * altitude-adaptive decimated 3D trajectory histories across all mission stages.
 *
 * Pure observer: never influences vehicle dynamics or flight software.
 */

import type { MissionEvent, Vec3 } from "../contracts";
import { vecDistance } from "../physics";

export interface FlightRecorderOptions {
  /** Prefix used when generating sequential event IDs (e.g. `"evt"` or `"launch-evt"`). */
  readonly idPrefix?: string;
  /** Maximum number of mission events retained in the ring buffer (default `80`). */
  readonly maxEvents?: number;
  /** Maximum number of trajectory history vertices before 2x uniform compaction (default `400`). */
  readonly maxHistoryPoints?: number;
  /** Minimum Euclidean spacing (m) before appending a new trajectory vertex. */
  readonly minSpacingFn?: (posEnuM: Vec3) => number;
}

const DEFAULT_MAX_EVENTS = 80;
const DEFAULT_MAX_HISTORY_POINTS = 400;
const DEFAULT_MIN_SPACING_FN = (): number => 50;

export class FlightRecorder {
  private readonly idPrefix: string;
  private readonly maxEvents: number;
  private readonly maxHistoryPoints: number;
  private readonly minSpacingFn: (posEnuM: Vec3) => number;

  private eventSeq = 0;
  private events: MissionEvent[] = [];
  private trajectoryHistoryEnuM: Vec3[] = [];

  constructor(options: FlightRecorderOptions = {}) {
    this.idPrefix = options.idPrefix ?? "evt";
    this.maxEvents = options.maxEvents ?? DEFAULT_MAX_EVENTS;
    this.maxHistoryPoints = options.maxHistoryPoints ?? DEFAULT_MAX_HISTORY_POINTS;
    this.minSpacingFn = options.minSpacingFn ?? DEFAULT_MIN_SPACING_FN;
  }

  /** Clear recorded events and trajectory history, optionally seeding the initial position. */
  public reset(initialPosEnuM?: Vec3): void {
    this.eventSeq = 0;
    this.events = [];
    this.trajectoryHistoryEnuM = initialPosEnuM ? [initialPosEnuM] : [];
  }

  /** Reset only the trajectory history (preserving recorded mission events across coordinate-frame handoffs). */
  public resetHistoryOnly(initialPosEnuM?: Vec3): void {
    this.trajectoryHistoryEnuM = initialPosEnuM ? [initialPosEnuM] : [];
  }

  /** Append a mission event. When the log is full, old keystrokes go before anything else. */
  public addEvent(
    missionTimeSec: number,
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    this.eventSeq += 1;
    this.events.push({
      id: `${this.idPrefix}-${this.eventSeq}`,
      missionTimeSec,
      kind,
      severity,
      title,
      detail,
    });
    if (this.events.length > this.maxEvents) {
      const oldKey = this.events.slice(0, -1).findIndex((e) => e.kind === "DSKY");
      this.events.splice(Math.max(0, oldKey), 1);
    }
  }

  /** Return a shallow copy of recorded mission events. */
  public getEvents(): MissionEvent[] {
    return [...this.events];
  }

  /**
   * Append `posEnuM` when separated from the previous vertex by at least `minSpacingFn(posEnuM)`.
   * Applies 2x uniform decimation compaction once `maxHistoryPoints` is exceeded.
   */
  public recordPosition(posEnuM: Vec3): void {
    const last = this.trajectoryHistoryEnuM[this.trajectoryHistoryEnuM.length - 1];
    const minSpacingM = this.minSpacingFn(posEnuM);
    if (!last || vecDistance(last, posEnuM) >= minSpacingM) {
      this.trajectoryHistoryEnuM.push(posEnuM);
      if (this.trajectoryHistoryEnuM.length > this.maxHistoryPoints) {
        const compacted: Vec3[] = [];
        for (let i = 0; i < this.trajectoryHistoryEnuM.length; i += 2) {
          compacted.push(this.trajectoryHistoryEnuM[i]);
        }
        compacted.push(posEnuM);
        this.trajectoryHistoryEnuM = compacted;
      }
    }
  }

  /** Return a shallow copy of the recorded trajectory vertices in ENU coordinates (m). */
  public getTrajectoryHistory(): Vec3[] {
    return [...this.trajectoryHistoryEnuM];
  }
}
