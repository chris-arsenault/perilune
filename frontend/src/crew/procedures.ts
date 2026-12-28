/** DSKY key sequences and the timeline on which the scripted crew uses them. */

import type { DskyKey } from "../contracts";

/** `V37E 66E`: select P66 rate-of-descent. */
export const SELECT_P66_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "6", "6", "ENTR"];

/** `V16N68E`: monitor range, time-to-go and velocity continuously. */
export const MONITOR_N68_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "6", "8", "ENTR"];

/** `V16N62E`: monitor velocity, altitude rate / altitude continuously. */
export const MONITOR_N62_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "6", "2", "ENTR"];

/** `V06N62E`: display velocity, altitude rate / altitude snapshot. */
export const DISPLAY_N62_KEYS: readonly DskyKey[] = ["VERB", "0", "6", "NOUN", "6", "2", "ENTR"];

/** `V16N40E`: monitor burn TGO, VG, and accumulated delta-V continuously. */
export const MONITOR_N40_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "4", "0", "ENTR"];

/** `V16N81E`: monitor delta-V and rendezvous/docking range continuously. */
export const MONITOR_N81_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "8", "1", "ENTR"];

export interface CrewProcedure {
  id: string;
  /** Mission time at which the first key is pressed (s). */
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

/**
 * Apollo 11 Saturn V Launch crew DSKY procedures (`COLOSSUS-249-PERILUNE` Program `P11`
 * monitoring while the IBM Saturn V LVDC flies primary ascent guidance).
 */
export const LAUNCH_PROCEDURES: readonly CrewProcedure[] = [
  { id: "launch-monitor-n62", missionTimeSec: 4.0, keys: MONITOR_N62_KEYS },
  { id: "launch-staging-n62", missionTimeSec: 165.0, keys: DISPLAY_N62_KEYS },
  { id: "launch-orbit-n62", missionTimeSec: 552.0, keys: MONITOR_N62_KEYS },
];

/**
 * Apollo 11 Cislunar & LOI crew DSKY procedures (`COLOSSUS-249-CISLUNAR`):
 * CMP Collins monitors S-IVB TLI under LVDC primary, TD&E after SECO-2 handoff,
 * and SPS LOI-1 burn parameters before far-side lunar orbit capture.
 */
export const CISLUNAR_PROCEDURES: readonly CrewProcedure[] = [
  { id: "cislunar-tli-n40", missionTimeSec: 2.0, keys: MONITOR_N40_KEYS },
  { id: "cislunar-tde-n62", missionTimeSec: 296.0, keys: MONITOR_N62_KEYS },
  { id: "cislunar-tde-preset-n62", missionTimeSec: 1802.0, keys: MONITOR_N62_KEYS },
  { id: "cislunar-loi-n40", missionTimeSec: 267_560.0, keys: MONITOR_N40_KEYS },
];

/**
 * Dynamic continuous-mission DSKY procedure templates keyed by flight milestone.
 * Scheduled at runtime onto `AutomatedCrew` as dynamic maneuver windows are computed.
 */
export const CONTINUOUS_MILESTONE_KEYS = {
  EPO_TLI_PREP: MONITOR_N40_KEYS,
  TDE_DOCKING: MONITOR_N62_KEYS,
  MCC2_BURN: MONITOR_N40_KEYS,
  LOI1_APPROACH: MONITOR_N40_KEYS,
  LOI2_BURN: MONITOR_N40_KEYS,
  LM_UNDOCKING: MONITOR_N81_KEYS,
  DOI_BURN: MONITOR_N40_KEYS,
} as const;
