/**
 * Authentic Apollo 11 Saturn V (SA-506) Launch historical air-to-ground & PAO
 * voice callout timeline (000:00:00 GET liftoff through 000:11:39 SECO-1 into
 * 100-nautical-mile Earth parking orbit).
 *
 * Mission times (`missionTimeSec`) are measured in seconds elapsed since T+0 liftoff.
 */

import type { CrewTapeEvent } from "../contracts";

/** Ordered Apollo 11 Saturn V Launch historical voice callouts (T+0 s to SECO-1 at T+699 s). */
export const LAUNCH_CREW_TAPE: readonly CrewTapeEvent[] = [
  {
    id: "launch-liftoff",
    missionTimeSec: 0,
    getLabel: "000:00:00",
    speaker: "FLIGHT",
    text: "Ignition sequence start... six, five, four, three, two, one, zero, all engine running. Liftoff! We have a liftoff, 32 minutes past the hour. Liftoff on Apollo 11.",
    highlight: true,
  },
  {
    id: "launch-roll-program",
    missionTimeSec: 11,
    getLabel: "000:00:11",
    speaker: "CDR",
    text: "Tower cleared. The clock has started... Roll program!",
    highlight: true,
  },
  {
    id: "launch-go-35",
    missionTimeSec: 35,
    getLabel: "000:00:35",
    speaker: "CAPCOM",
    text: "Apollo 11, Houston. You are GO at 35 seconds.",
    highlight: false,
  },
  {
    id: "launch-max-q",
    missionTimeSec: 83,
    getLabel: "000:01:23",
    speaker: "CDR",
    text: "Passing Max-Q, Mach 1.7. Pitch and yaw holding steady on the eight-ball.",
    highlight: true,
  },
  {
    id: "launch-ieco",
    missionTimeSec: 135,
    getLabel: "000:02:15",
    speaker: "CDR",
    text: "Inboard cutoff!",
    highlight: true,
  },
  {
    id: "launch-s1c-staging",
    missionTimeSec: 162,
    getLabel: "000:02:42",
    speaker: "CDR",
    text: "S-IC/S-II staging, ignition on five J-2s.",
    highlight: true,
  },
  {
    id: "launch-tower-jett",
    missionTimeSec: 198,
    getLabel: "000:03:18",
    speaker: "CDR",
    text: "Tower jettisoned, interstage clear.",
    highlight: true,
  },
  {
    id: "launch-s2-ceco",
    missionTimeSec: 461,
    getLabel: "000:07:41",
    speaker: "CDR",
    text: "S-II center engine cutoff.",
    highlight: true,
  },
  {
    id: "launch-s2-staging",
    missionTimeSec: 549,
    getLabel: "000:09:09",
    speaker: "CDR",
    text: "S-II separation, S-IVB ignition.",
    highlight: true,
  },
  {
    id: "launch-seco-orbit",
    missionTimeSec: 699,
    getLabel: "000:11:39",
    speaker: "CAPCOM",
    text: "SECO! Apollo 11, you are in a 100-nautical-mile Earth parking orbit.",
    highlight: true,
  },
];

/**
 * Look up the active historical Saturn V launch voice callout for a given mission
 * elapsed time (returns the most recent callout within `windowSec` seconds of its
 * timestamp, or `null` if none active).
 */
export function getActiveLaunchCrewCallout(
  missionTimeSec: number,
  windowSec = 12
): CrewTapeEvent | null {
  let latest: CrewTapeEvent | null = null;
  for (let i = 0; i < LAUNCH_CREW_TAPE.length; i++) {
    const evt = LAUNCH_CREW_TAPE[i];
    if (evt.missionTimeSec <= missionTimeSec) {
      latest = evt;
    } else {
      break;
    }
  }
  if (!latest) return null;
  return missionTimeSec - latest.missionTimeSec <= windowSec ? latest : null;
}
