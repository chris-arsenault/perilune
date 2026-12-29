/** DSKY key sequences and the timeline on which the scripted crew uses them. */

import type { AscentPad, DskyKey, EntryPad, ManeuverPad, Vec3 } from "../contracts";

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

/** `V16N81E`: monitor the next burn: forward, right and down (0.1 m/s). */
export const MONITOR_N81_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "8", "1", "ENTR"];

/** `V16N54E`: monitor range (100 m), range rate (0.1 m/s) and Columbia's elevation (0.1 deg). */
export const MONITOR_N54_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "5", "4", "ENTR"];

/** `V16N74E`: monitor time to go (s) and velocity still to be gained (0.1 m/s). */
export const MONITOR_N74_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "7", "4", "ENTR"];

/** `V16N65E`: watch the computer's clock (h, min, s). */
export const MONITOR_N65_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "6", "5", "ENTR"];

/** `V16N93E`: the platform torquing angles loaded, then how far `V42` has turned it. */
export const MONITOR_N93_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "9", "3", "ENTR"];

/** `V37E 15E`: select CMC Program P15 (Translunar Injection). */
const SELECT_P15_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "1", "5", "ENTR"];

/** `V37E 20E`: select Program P20 (CMC: docking under the hand controllers; LGC: rendezvous navigation). */
export const SELECT_P20_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "2", "0", "ENTR"];

/** `V79E`: start the passive thermal control roll. */
export const START_PTC_KEYS: readonly DskyKey[] = ["VERB", "7", "9", "ENTR"];

/** `V37E 12E`: select LGC Program P12 (Powered Ascent Guidance). */
export const SELECT_P12_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "1", "2", "ENTR"];

/** `V37E 32E`: select LGC Program P32 (Concentric Sequence Initiation — CSI). */
export const SELECT_P32_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "3", "2", "ENTR"];

/** `V37E 33E`: select LGC Program P33 (Constant Delta Height — CDH). */
export const SELECT_P33_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "3", "3", "ENTR"];

/** `V37E 34E`: select LGC Program P34 (Terminal Phase Initiation — TPI). */
export const SELECT_P34_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "3", "4", "ENTR"];

/** `V37E 35E`: select LGC Program P35 (Terminal Phase Finalization — TPF / Braking). */
export const SELECT_P35_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "3", "5", "ENTR"];

/** `V37E 41E`: select LGC Program P41 (RCS burn). */
export const SELECT_P41_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "4", "1", "ENTR"];

/** `V16N76E`: monitor P12 Powered Ascent horizontal velocity, radial rate, and altitude continuously. */
export const MONITOR_N76_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "7", "6", "ENTR"];

/** `V37E 00E`: select CMC Program P00 (Idling / Coast Monitor). */
export const SELECT_P00_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "0", "0", "ENTR"];

/** `V37E 40E`: select CMC Program P40 (SPS Burn — TEI / MCC). */
export const SELECT_P40_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "4", "0", "ENTR"];

/** `V37E 61E`: select CMC Program P61 (Entry Preparation). */
export const SELECT_P61_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "6", "1", "ENTR"];

/** `V37E 62E`: select CMC Program P62 (CM/SM Separation). */
export const SELECT_P62_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "6", "2", "ENTR"];

/** `V37E 63E`: select P63 (Entry Initialization in the CMC, Braking Phase in the LGC). */
export const SELECT_P63_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "6", "3", "ENTR"];

/** `V37E 68E`: tell the LGC that the ship has landed. */
export const SELECT_P68_KEYS: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "6", "8", "ENTR"];

/** `V16N64E`: monitor Entry G-load (x10), Earth speed (m/s), and Range-to-Hornet (km) continuously. */
export const MONITOR_N64_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "6", "4", "ENTR"];

/** `V16N67E`: monitor Final Phase Range-to-Hornet (km), Alt (0.1 km), and Speed (m/s) continuously. */
export const MONITOR_N67_KEYS: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "6", "7", "ENTR"];

/** `PRO`: acknowledge flashing LGC V06/V37 prompt (e.g., P12 ignition proceed). */
export const PROCEED_KEYS: readonly DskyKey[] = ["PRO"];

/** `KEY REL`: release DSKY alarm / keyboard lock. */
export const KEY_REL_KEYS: readonly DskyKey[] = ["KEY_REL"];

export interface CrewProcedure {
  id: string;
  /** Mission time at which the first key is pressed (s). */
  missionTimeSec: number;
  keys: readonly DskyKey[];
  /** A switch thrown at that time, besides any keys. */
  action?: "SEPARATE_SM";
}

/**
 * Aldrin called up the V16N68 monitor shortly before the first 1202. That display adds a
 * job every cycle, so with the radar stealing time it is core sets that run out first.
 */
export const APOLLO11_PROCEDURES: readonly CrewProcedure[] = [
  { id: "monitor-n68", missionTimeSec: 317.1, keys: MONITOR_N68_KEYS },
];

/**
 * Apollo 11 Saturn V Launch crew DSKY procedures (`COLOSSUS-249` Program `P11`
 * monitoring while the IBM Saturn V LVDC flies primary ascent guidance).
 */
export const LAUNCH_PROCEDURES: readonly CrewProcedure[] = [
  { id: "launch-monitor-n62", missionTimeSec: 4.0, keys: MONITOR_N62_KEYS },
  { id: "launch-staging-n62", missionTimeSec: 165.0, keys: DISPLAY_N62_KEYS },
  { id: "launch-orbit-n62", missionTimeSec: 552.0, keys: MONITOR_N62_KEYS },
];

/** Leaving `P11` in parking orbit: idle in `P00`, watching the clock. */
export const PARKING_ORBIT_KEYS: readonly DskyKey[] = [...SELECT_P00_KEYS, ...MONITOR_N65_KEYS];

/**
 * Dynamic Stage 5 TEI, Reentry & Splashdown DSKY procedure templates keyed by milestone.
 * Typed through real Block II CH15 / CH32 DSKY keystrokes by `AutomatedCrew` in `AUTO`.
 * After separation the CMC steps from `P63` to `P67` on its own; the crew only calls up displays.
 */
export const REENTRY_MILESTONE_KEYS = {
  P00_COAST_MONITOR: [...SELECT_P00_KEYS, ...MONITOR_N62_KEYS] as readonly DskyKey[],
  P00_COAST_PTC: [...SELECT_P00_KEYS, ...START_PTC_KEYS, ...MONITOR_N62_KEYS] as readonly DskyKey[],
  P61_ENTRY_PREP: SELECT_P61_KEYS,
  P62_SM_SEP: SELECT_P62_KEYS,
  ENTRY_N64_MONITOR: MONITOR_N64_KEYS,
  FINAL_N67_MONITOR: MONITOR_N67_KEYS,
  PROCEED: PROCEED_KEYS,
  KEY_REL: KEY_REL_KEYS,
} as const;

/** Three five-digit registers keyed in with `V25`. Throws on a value the registers cannot hold. */
function loadKeys(noun: string, values: readonly number[]): DskyKey[] {
  const keys = ["VERB", "2", "5", "NOUN", ...noun, "ENTR"] as DskyKey[];
  for (const value of values) {
    const digits = Math.round(Math.abs(value)).toString().padStart(5, "0");
    if (!/^\d{5}$/.test(digits)) {
      throw new RangeError(`N${noun} cannot take ${value}: a DSKY register holds five digits`);
    }
    keys.push(value < 0 ? "MINUS" : "PLUS", ...(digits.split("") as DskyKey[]), "ENTR");
  }
  return keys;
}

/** Turn the platform: torquing angles by `V25 N93` (0.001 deg about X, Y, Z), then `V42`. */
export function platformTorqueKeys(anglesDeg: Vec3): readonly DskyKey[] {
  const values = anglesDeg.map((deg) => Math.min(99_999, Math.max(-99_999, deg * 1_000)));
  return [...loadKeys("93", values), "VERB", "4", "2", "ENTR"];
}

/** Load the entry PAD's separation gimbal angles (`N22`) and start entry preparation (`P61`). */
export function entryPadKeys(pad: EntryPad): readonly DskyKey[] {
  const angles = pad.gimbalDeg.map((deg) => Math.round(deg * 100) % 36_000);
  return [...loadKeys("22", angles), ...SELECT_P61_KEYS];
}

const FEET_PER_METRE = 1 / 0.3048;

/** Key a mission time under a noun: hours, minutes, seconds x 100. */
function timeKeys(noun: string, tSec: number): DskyKey[] {
  const cs = Math.round(tSec * 100);
  return loadKeys(noun, [Math.floor(cs / 360_000), Math.floor(cs / 6_000) % 60, cs % 6_000]);
}

/** `V25 N33` load of an ignition time (h, min, s x 100). */
function loadTimeKeys(tIgnSec: number): readonly DskyKey[] {
  return timeKeys("33", tIgnSec);
}

/** Select P30 and load the ignition time: `V37E30E`, then `V25 N33`. */
export function ignitionTimeKeys(tIgnSec: number): readonly DskyKey[] {
  return [...(["VERB", "3", "7", "ENTR", "3", "0", "ENTR"] as const), ...loadTimeKeys(tIgnSec)];
}

/** `V25` loads of ignition time and gimbal angles from a PAD. */
function padTimeAndAttitudeKeys(pad: ManeuverPad): DskyKey[] {
  const angles = pad.gimbalDeg.map((deg) => Math.round(deg * 100) % 36_000);
  return [...loadTimeKeys(pad.tIgnSec), ...loadKeys("22", angles)];
}

/**
 * Key a maneuver PAD into the CMC or LGC and hand the burn to it: `V37E30E`, then ignition time
 * (`N33`: h, min, s x 100), gimbal angles (`N22`: 0.01 deg) and velocity to be gained
 * (`N81`: 0.1 ft/s along the thrust axis), then `V37E40E` with the `N40` burn monitor.
 */
export function maneuverPadKeys(pad: ManeuverPad): readonly DskyKey[] {
  return [
    ...(["VERB", "3", "7", "ENTR", "3", "0", "ENTR"] as const),
    ...padTimeAndAttitudeKeys(pad),
    ...loadKeys("81", [pad.deltaVMps * FEET_PER_METRE * 10, 0, 0]),
    ...MONITOR_N40_KEYS,
    ...SELECT_P40_KEYS,
  ];
}

/** Select P12 and load the ascent PAD: liftoff time (`N33`) and insertion speeds (`N76`: 0.1 m/s). */
export function ascentPadKeys(pad: AscentPad): readonly DskyKey[] {
  return [
    ...SELECT_P12_KEYS,
    ...timeKeys("33", pad.liftoffSec),
    ...loadKeys("76", [pad.horizontalMps * 10, pad.radialMps * 10, 0]),
    ...MONITOR_N74_KEYS,
  ];
}

/** Select P32 and load the times of CSI (`N11`) and TPI (`N37`). */
export function coellipticKeys(pad: AscentPad): readonly DskyKey[] {
  return [
    ...SELECT_P32_KEYS,
    ...timeKeys("11", pad.csiSec),
    ...timeKeys("37", pad.tpiSec),
    ...MONITOR_N74_KEYS,
  ];
}

/**
 * Key the injection PAD into `P15`, which counts down and measures the burn beside the LVDC. The
 * velocity goes in the second register of `N95` in whole ft/s: in the 0.1 ft/s of `N81` an
 * injection has six digits.
 */
export function injectionPadKeys(pad: ManeuverPad): readonly DskyKey[] {
  return [
    ...SELECT_P15_KEYS,
    ...padTimeAndAttitudeKeys(pad),
    ...loadKeys("95", [0, pad.deltaVMps * FEET_PER_METRE, 0]),
    ...MONITOR_N40_KEYS,
  ];
}
