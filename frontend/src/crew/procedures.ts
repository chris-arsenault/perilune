/** DSKY key sequences and the timeline on which the scripted crew uses them. */

import type { DskyKey } from "../contracts";

/** `V37E 66E`: select P66 rate-of-descent. */
export const SELECT_P66_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "6", "6", "ENTR"];

/** `V16N68E`: monitor range, time-to-go and velocity continuously. */
export const MONITOR_N68_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "6", "8", "ENTR"];

export interface CrewProcedure {
  id: string;
  /** Mission time at which the first key is pressed (s since PDI). */
  missionTimeSec: number;
  keys: readonly DskyKey[];
}

/**
 * Aldrin called up the V16N68 monitor shortly before the first 1202. That display adds a
 * job every cycle, so with the radar stealing time it is core sets that run out first.
 */
export const APOLLO11_PROCEDURES: readonly CrewProcedure[] = [
  { id: "monitor-n68", missionTimeSec: 317.1, keys: MONITOR_N68_KEYS },
];
