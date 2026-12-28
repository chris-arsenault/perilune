/**
 * Authentic Apollo 11 Stage 4 Lunar Ascent & Rendezvous (`LUNAR_ASCENT_RENDEZVOUS`)
 * air-to-ground voice callout timeline and dynamic milestone builders.
 *
 * Mission times in `ASCENT_CREW_TAPE` are referenced to nominal `ASCENT_LIFTOFF` `t = 0`
 * (`124:22:00` GET, July 21, 1969 — 17:54:00 UTC). Dynamic continuous flights invoke
 * `buildAscentCrewCallout(...)` directly at solved flight milestones with live GET.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { CrewTapeEvent } from "../contracts";
import { getActiveTapeEvent } from "./tapeLookup";

/** Milestone identifiers for authentic Apollo 11 Lunar Ascent & Rendezvous callouts. */
export type AscentMilestoneCalloutId =
  | "SURFACE_STAY"
  | "PYRO_STAGING"
  | "ASCENT_LIFTOFF"
  | "ASCENT_PITCHOVER"
  | "ASCENT_INSERTION"
  | "CSI_BURN"
  | "CDH_BURN"
  | "TPI_IGNITION"
  | "TPF_BRAKING"
  | "DOCKING_APPROACH"
  | "HARD_DOCK";

const ASCENT_CALLOUT_TEMPLATES: Readonly<
  Record<
    AscentMilestoneCalloutId,
    {
      readonly speaker: CrewTapeEvent["speaker"];
      readonly text: string;
      readonly highlight: boolean;
    }
  >
> = {
  SURFACE_STAY: {
    speaker: "CAPCOM",
    text: "Eagle, Houston. You're cleared for takeoff — standing by for lunar liftoff window.",
    highlight: true,
  },
  PYRO_STAGING: {
    speaker: "LMP",
    text: "Fire in the hole — staging pyros armed, umbilical guillotine severed.",
    highlight: true,
  },
  ASCENT_LIFTOFF: {
    speaker: "LMP",
    text: "9, 8, 7, 6, 5, abort stage, engine arm, ascent... proceed! Very smooth, very quiet ride!",
    highlight: true,
  },
  ASCENT_PITCHOVER: {
    speaker: "CDR",
    text: "Pitchover at 10 seconds — 50 degrees, climbing out West over Tranquility Base.",
    highlight: true,
  },
  ASCENT_INSERTION: {
    speaker: "LMP",
    text: "Cutoff! 5,532 feet per second — Eagle is back in lunar orbit, 9 by 47 miles!",
    highlight: true,
  },
  CSI_BURN: {
    speaker: "CDR",
    text: "CSI ignition — raising perilune into the coelliptic corridor below Columbia.",
    highlight: true,
  },
  CDH_BURN: {
    speaker: "LMP",
    text: "CDH complete — constant 15-mile delta height below Columbia, orbital plane aligned.",
    highlight: true,
  },
  TPI_IGNITION: {
    speaker: "CDR",
    text: "Columbia at 26.6 degrees elevation — TPI ignition, 130-degree intercept transfer underway!",
    highlight: true,
  },
  TPF_BRAKING: {
    speaker: "CDR",
    text: "Rendezvous radar locked — TPF braking gates underway, closing smoothly on Columbia.",
    highlight: true,
  },
  DOCKING_APPROACH: {
    speaker: "CDR",
    text: "Stationkeeping at 100 feet — nose-to-drogue aligned with Columbia, closing at half a foot per second.",
    highlight: true,
  },
  HARD_DOCK: {
    speaker: "CAPCOM",
    text: "Capture latch confirmed — hard dock! Welcome back aboard Columbia, Eagle.",
    highlight: true,
  },
};

function formatGetLabel(getSec: number): string {
  const clamped = Math.max(0, Math.floor(Number.isFinite(getSec) ? getSec : 0));
  const hh = Math.floor(clamped / 3600);
  const mm = Math.floor((clamped % 3600) / 60);
  const ss = clamped % 60;
  return `${String(hh).padStart(3, "0")}:${String(mm).padStart(2, "0")}:${String(ss).padStart(2, "0")}`;
}

/** Construct an authentic timestamped `CrewTapeEvent` for a Stage 4 Lunar Ascent & Rendezvous milestone. */
export function buildAscentCrewCallout(
  id: AscentMilestoneCalloutId,
  missionTimeSec: number,
  getSec: number
): CrewTapeEvent {
  const tpl = ASCENT_CALLOUT_TEMPLATES[id];
  return {
    id: `ascent-${id.toLowerCase()}`,
    missionTimeSec,
    getLabel: formatGetLabel(getSec),
    speaker: tpl.speaker,
    text: tpl.text,
    highlight: tpl.highlight,
  };
}

/** Ordered Apollo 11 Lunar Ascent & Rendezvous historical voice callouts (relative to liftoff t = 0). */
export const ASCENT_CREW_TAPE: readonly CrewTapeEvent[] = [
  buildAscentCrewCallout("SURFACE_STAY", -120, 447_600),
  buildAscentCrewCallout("PYRO_STAGING", -2, 447_718),
  buildAscentCrewCallout("ASCENT_LIFTOFF", 0, 447_720),
  buildAscentCrewCallout("ASCENT_PITCHOVER", 10, 447_730),
  buildAscentCrewCallout("ASCENT_INSERTION", 435, 448_155),
  buildAscentCrewCallout("CSI_BURN", 3_420, 451_140),
  buildAscentCrewCallout("CDH_BURN", 6_900, 454_620),
  buildAscentCrewCallout("TPI_IGNITION", 9_720, 457_440),
  buildAscentCrewCallout("TPF_BRAKING", 12_250, 459_970),
  buildAscentCrewCallout("DOCKING_APPROACH", 12_450, 460_170),
  buildAscentCrewCallout("HARD_DOCK", 12_780, 460_500),
];

/**
 * Look up the active historical Apollo 11 Lunar Ascent & Rendezvous voice callout for a given
 * mission elapsed time relative to liftoff (returns `null` outside `windowSec`).
 */
export function getActiveAscentCrewCallout(
  missionTimeSec: number,
  windowSec = 20
): CrewTapeEvent | null {
  return getActiveTapeEvent(ASCENT_CREW_TAPE, missionTimeSec, windowSec);
}
