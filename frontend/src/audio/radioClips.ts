import type { CrewTapeEvent } from "../contracts";

// Seconds into the bundled recording, duration, then subtitles relative to each cut.
// The archive timecodes in apollo11.md are provenance only. Parallel controller
// chatter can overlap the foreground exchange on the CAPCOM headset.
type Line = readonly [at: number, speaker: CrewTapeEvent["speaker"], text: string];
interface Clip {
  start: number;
  duration: number;
  lines: readonly Line[];
}
function clip(start: number, duration: number, ...lines: Line[]): Clip {
  return { start, duration, lines };
}

export const radioClips = {
  clock: clip(0, 1.37, [0, "CDR", "Roger. Clock."]),
  tower: clip(
    1.62,
    5.5,
    [0, "FLIGHT", "Clear the tower."],
    [2.25, "CDR", "Roger, we got a roll program."],
    [4.25, "CAPCOM", "Roger, roll."]
  ),
  inboard: clip(
    7.37,
    4.8,
    [0, "CDR", "Inboard cutoff."],
    [2.55, "CAPCOM", "We confirm inboard cutoff."]
  ),
  staging: clip(12.42, 3.3, [0, "CDR", "Staging."], [2, "CDR", "And ignition."]),
  skirt: clip(
    15.97,
    5.24,
    [0, "CDR", "We've got skirt sep."],
    [2.55, "CAPCOM", "Roger. We confirm skirt sep."]
  ),
  escapeTower: clip(21.46, 2.55, [0, "CDR", "Tower's gone."], [1.1, "CAPCOM", "Roger, tower."]),
  secondInboard: clip(
    24.26,
    5.5,
    [0, "CDR", "Inboard cutoff."],
    [1.95, "CAPCOM", "Roger. We confirm."]
  ),
  orbit: clip(
    30.01,
    4.91,
    [0, "CAPCOM", "Apollo 11, this is Houston."],
    [2, "CAPCOM", "You are confirmed go for orbit."]
  ),
  tli: clip(
    35.17,
    10.56,
    [0, "CAPCOM", "Apollo 11, this is Houston."],
    [2.05, "CAPCOM", "You are go for TLI. Over."],
    [7.55, "CMP", "Apollo 11. Thank you."],
    [9.55, "CAPCOM", "Roger. Out."]
  ),
  undock: clip(
    45.98,
    7.05,
    [0, "CDR", "Roger. Eagle is undocked."],
    [2, "CAPCOM", "Roger. How does it look, Neil?"],
    [3.35, "CDR", "The Eagle has wings."],
    [4.8, "CAPCOM", "Rog."],
    [5.65, "CDR", "Looking good."]
  ),
  ignition: clip(53.28, 2.14, [0, "LMP", "Ignition. Ten percent."]),
  radar: clip(
    55.67,
    2.94,
    [0, "FLIGHT", "Okay, we got data back."],
    [1.3, "FLIGHT", "Radar, Flight, looks good."]
  ),
  // Two adjacent cuts of the same exchange, omitting unrelated loop traffic.
  alarm1202: clip(
    59.72,
    11.8,
    [0, "CDR", "It's a 1202."],
    [2.1, "LMP", "1202."],
    [3.75, "CDR", "Give us a reading on the 1202 program alarm."],
    [6.45, "GUIDO", "We're go on that, Flight."],
    [9, "CAPCOM", "Roger. We got you. We're go on that alarm."]
  ),
  approach: clip(71.77, 2.4, [0, "FLIGHT", "Okay, they got 64."]),
  go: clip(
    74.42,
    4.3,
    [0, "FLIGHT", "CAPCOM, we're go for landing."],
    [1.85, "CAPCOM", "Eagle, Houston. You're go for landing. Over."]
  ),
  alarm1201: clip(
    78.97,
    7.2,
    [0, "LMP", "1201."],
    [2, "CAPCOM", "Roger. 1201 alarm."],
    [4.8, "CAPCOM", "We're go. Same type. We're go."]
  ),
  contact: clip(86.42, 1.45, [0, "LMP", "Contact light."]),
  landed: clip(
    88.12,
    16.34,
    [0, "CAPCOM", "We copy you down, Eagle."],
    [2.25, "FLIGHT", "Okay, everybody, T1. Stand by for T1."],
    [4.95, "CDR", "Houston, Tranquility Base here."],
    [7.4, "CDR", "The Eagle has landed."],
    [8.95, "CAPCOM", "Roger, Tranquility. We copy you on the ground."],
    [12.1, "CAPCOM", "You got a bunch of guys about to turn blue."],
    [14.5, "CAPCOM", "We're breathing again. Thanks a lot."]
  ),
  ascent: clip(104.71, 3.3, [0, "LMP", "Beautiful. 26, 36 feet per second up."]),
  insertion: clip(108.26, 3.6, [0, "CAPCOM", "Eagle, roger. We copy. It's great. Go."]),
  mains: clip(112.11, 2.55, [0, "RECOVERY", "I understand they have three chutes."]),
  splash: clip(
    114.91,
    8.4,
    [0, "RECOVERY", "Flight, we understand a splashdown report."],
    [2.45, "RECOVERY", "We'll confirm."],
    [3.25, "FLIGHT", "Okay. Give us a stable position, please."],
    [6.8, "RECOVERY", "Splashdown confirmed."]
  ),
  // Jack King on NASA's launch feed. The second cut waits for clamp release.
  countdown: clip(
    123.66,
    16.68,
    [0, "PAO", "T-minus 15 seconds."],
    [1.85, "PAO", "Guidance is internal."],
    [3.85, "PAO", "12…"],
    [4.75, "PAO", "11…"],
    [5.65, "PAO", "10…"],
    [6.6, "PAO", "9…"],
    [7.65, "PAO", "Ignition sequence start."],
    [10, "PAO", "6…"],
    [11, "PAO", "5…"],
    [12, "PAO", "4…"],
    [12.85, "PAO", "3…"],
    [13.9, "PAO", "2…"],
    [14.95, "PAO", "1…"],
    [15.95, "PAO", "Zero."]
  ),
  liftoff: clip(
    140.34,
    8.24,
    [0, "PAO", "All engines running."],
    [1.95, "PAO", "Liftoff! We have a liftoff."],
    [4.3, "PAO", "32 minutes past the hour."],
    [6.45, "PAO", "Liftoff on Apollo 11."]
  ),
};
export type RadioCue = keyof typeof radioClips;
