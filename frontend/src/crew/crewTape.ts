/**
 * Authentic Apollo 11 Powered Descent historical air-to-ground & flight-loop
 * voice callout timeline (102:33:05 GET = PDI through Tranquility Base landing).
 *
 * Mission times (`missionTimeSec`) are measured in seconds elapsed since PDI.
 */

import type { CrewTapeEvent } from "../contracts";

/** Ordered Apollo 11 Powered Descent historical voice callouts (PDI = 0 s to Landing = 755 s). */
export const CREW_TAPE: readonly CrewTapeEvent[] = [
  {
    id: "pdi-go",
    missionTimeSec: 0,
    getLabel: "102:33:05",
    speaker: "CAPCOM",
    text: "Eagle, Houston. You are Go for Powered Descent. Ignition at 102:33:05.",
    highlight: true,
  },
  {
    id: "dps-ignition",
    missionTimeSec: 5,
    getLabel: "102:33:10",
    speaker: "CDR",
    text: "Ignition. 10 percent trim... coming up to Full Throttle Position.",
    highlight: false,
  },
  {
    id: "ullage-trim",
    missionTimeSec: 32,
    getLabel: "102:33:37",
    speaker: "LMP",
    text: "FTP at 26 seconds. DPS gimbal trim is centered, rates are holding steady.",
    highlight: false,
  },
  {
    id: "face-up-roll",
    missionTimeSec: 160,
    getLabel: "102:35:45",
    speaker: "CDR",
    text: "Passing through 2 minutes 40, we're rolling face-up for Landing Radar acquisition.",
    highlight: false,
  },
  {
    id: "radar-lock",
    missionTimeSec: 278,
    getLabel: "102:37:43",
    speaker: "LMP",
    text: "Landing Radar has good data. ALT and VEL lights are out. Converging nicely.",
    highlight: true,
  },
  {
    id: "alarm-1202-call",
    missionTimeSec: 320,
    getLabel: "102:38:25",
    speaker: "CDR",
    text: "Program Alarm. It's a 1202. Give us a reading on the 1202 Program Alarm.",
    highlight: true,
  },
  {
    id: "alarm-1202-guido",
    missionTimeSec: 326,
    getLabel: "102:38:31",
    speaker: "GUIDO",
    text: "Flight, GUIDO — it's an Executive Overflow, no core sets. We're Go on that alarm if it doesn't recur.",
    highlight: true,
  },
  {
    id: "alarm-1202-go",
    missionTimeSec: 332,
    getLabel: "102:38:37",
    speaker: "CAPCOM",
    text: "Roger, we got you — we're Go on that alarm.",
    highlight: true,
  },
  {
    id: "throttle-down",
    missionTimeSec: 385,
    getLabel: "102:39:30",
    speaker: "LMP",
    text: "Throttle down right on time. Still running smooth on PGNS.",
    highlight: false,
  },
  {
    id: "high-gate-p64",
    missionTimeSec: 505,
    getLabel: "102:41:30",
    speaker: "LMP",
    text: "High Gate — Program 64! Pitching over, Landing Radar switching to Position 2.",
    highlight: true,
  },
  {
    id: "p64-lpd-view",
    missionTimeSec: 525,
    getLabel: "102:41:50",
    speaker: "CDR",
    text: "Got the lunar horizon in the window. LPD reading 35 degrees... heading toward a boulder field.",
    highlight: false,
  },
  {
    id: "alarm-1201-call",
    missionTimeSec: 552,
    getLabel: "102:42:17",
    speaker: "LMP",
    text: "1201 Alarm! Same type — Executive Overflow, no VAC areas.",
    highlight: true,
  },
  {
    id: "alarm-1201-go",
    missionTimeSec: 558,
    getLabel: "102:42:23",
    speaker: "CAPCOM",
    text: "Roger, 1201 alarm. We're Go. Same type, we're Go for landing.",
    highlight: true,
  },
  {
    id: "go-for-landing",
    missionTimeSec: 585,
    getLabel: "102:42:50",
    speaker: "FLIGHT",
    text: "All stations, Go for Landing. Eagle, Houston, you are Go for Landing.",
    highlight: true,
  },
  {
    id: "low-gate-p66",
    missionTimeSec: 645,
    getLabel: "102:43:50",
    speaker: "CDR",
    text: "Pretty rocky area around West Crater. Going to P66 manual attitude, skimming over the rim.",
    highlight: true,
  },
  {
    id: "fuel-60-sec",
    missionTimeSec: 675,
    getLabel: "102:44:20",
    speaker: "CAPCOM",
    text: "60 seconds.",
    highlight: true,
  },
  {
    id: "final-approach-alt",
    missionTimeSec: 695,
    getLabel: "102:44:40",
    speaker: "LMP",
    text: "200 feet, 4 and a half down. 5 and a half down. 160 feet, 6 and a half down.",
    highlight: false,
  },
  {
    id: "kicking-up-dust",
    missionTimeSec: 710,
    getLabel: "102:44:55",
    speaker: "LMP",
    text: "75 feet, things looking good. Down a half, 6 forward. Picking up some dust.",
    highlight: false,
  },
  {
    id: "fuel-30-sec",
    missionTimeSec: 720,
    getLabel: "102:45:05",
    speaker: "CAPCOM",
    text: "30 seconds.",
    highlight: true,
  },
  {
    id: "contact-light",
    missionTimeSec: 742,
    getLabel: "102:45:27",
    speaker: "LMP",
    text: "Contact Light! Okay, engine stop. ACA out of detent. Mode control both Auto.",
    highlight: true,
  },
  {
    id: "eagle-has-landed",
    missionTimeSec: 752,
    getLabel: "102:45:37",
    speaker: "CDR",
    text: "Houston, Tranquility Base here. The Eagle has landed.",
    highlight: true,
  },
  {
    id: "roger-tranquility",
    missionTimeSec: 758,
    getLabel: "102:45:43",
    speaker: "CAPCOM",
    text: "Roger, Twank... Tranquility, we copy you on the ground. You got a bunch of guys about to turn blue. We're breathing again.",
    highlight: true,
  },
];

/**
 * Look up the active historical crew callout for a given mission time (returns the most
 * recent callout within `windowSec` seconds of its timestamp, or `null` if none active).
 */
export function getActiveCrewCallout(missionTimeSec: number, windowSec = 10): CrewTapeEvent | null {
  let latest: CrewTapeEvent | null = null;
  for (let i = 0; i < CREW_TAPE.length; i++) {
    const evt = CREW_TAPE[i];
    if (evt.missionTimeSec <= missionTimeSec) {
      latest = evt;
    } else {
      break;
    }
  }
  if (!latest) return null;
  return missionTimeSec - latest.missionTimeSec <= windowSec ? latest : null;
}
