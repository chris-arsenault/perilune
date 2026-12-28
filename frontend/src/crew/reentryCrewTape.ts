/**
 * Authentic Apollo 11 Stage 5: Trans-Earth Injection, Reentry & Pacific Splashdown
 * (`TEI_REENTRY_SPLASHDOWN`) air-to-ground voice callout timeline and dynamic builders.
 *
 * Mission times in `REENTRY_CREW_TAPE` are referenced to historical Apollo 11 GET
 * (`135:23:42` GET TEI ignition = `487,422 s` through `195:18:35` GET splashdown).
 * Dynamic continuous flights invoke `buildReentryCrewCallout(...)` directly at solved
 * flight milestones with live GET.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { CrewTapeEvent } from "../contracts";
import { getActiveTapeEvent } from "./tapeLookup";

/** Milestone identifiers for authentic Apollo 11 Return, Reentry & Splashdown callouts. */
export type ReentryMilestoneCalloutId =
  | "LM_JETTISON"
  | "TEI_IGNITION"
  | "TEI_CUTOFF"
  | "TRANSEARTH_COAST"
  | "MCC_RETURN"
  | "SM_JETTISON"
  | "ENTRY_INTERFACE"
  | "ENTRY_BLACKOUT"
  | "BLACKOUT_EXIT"
  | "DROGUE_DEPLOY"
  | "MAIN_CHUTES"
  | "SPLASHDOWN";

const REENTRY_CALLOUT_TEMPLATES: Readonly<
  Record<
    ReentryMilestoneCalloutId,
    {
      readonly speaker: CrewTapeEvent["speaker"];
      readonly text: string;
      readonly highlight: boolean;
    }
  >
> = {
  LM_JETTISON: {
    speaker: "CDR",
    text: "Eagle ascent stage jettisoned — hatch secure, Columbia is solo and configured for Trans-Earth Injection.",
    highlight: true,
  },
  TEI_IGNITION: {
    speaker: "LMP",
    text: "Far-side LOS — P40 SPS ignition! Two and a half minutes to break lunar orbit and head home.",
    highlight: true,
  },
  TEI_CUTOFF: {
    speaker: "CAPCOM",
    text: "AOS! Columbia, Houston — welcome back around the corner, right on time. Time to come home!",
    highlight: true,
  },
  TRANSEARTH_COAST: {
    speaker: "CDR",
    text: "Trans-Earth Injection complete — 60-hour coast back to Earth underway, all systems nominal.",
    highlight: false,
  },
  MCC_RETURN: {
    speaker: "LMP",
    text: "Midcourse correction MCC-5 complete — Earth entry corridor locked on -6.48 degrees.",
    highlight: true,
  },
  SM_JETTISON: {
    speaker: "CDR",
    text: "Program 62 — Service Module jettisoned! CM-107 rotating heat shield forward for Entry Interface.",
    highlight: true,
  },
  ENTRY_INTERFACE: {
    speaker: "CAPCOM",
    text: "Entry Interface at 400,000 feet — Mach 36, 11 kilometers per second. See you in the Pacific, Apollo 11.",
    highlight: true,
  },
  ENTRY_BLACKOUT: {
    speaker: "GUIDO",
    text: "0.05G and plasma sheath rising — entering S-band communications blackout, P64 bank guidance active.",
    highlight: true,
  },
  BLACKOUT_EXIT: {
    speaker: "CAPCOM",
    text: "Apollo 11, ARIA — loud and clear out of blackout! Peak G and heating behind you, tracking downrange to Hornet.",
    highlight: true,
  },
  DROGUE_DEPLOY: {
    speaker: "CDR",
    text: "24,000 feet — apex cover off, two drogue chutes out and holding steady!",
    highlight: true,
  },
  MAIN_CHUTES: {
    speaker: "LMP",
    text: "10,000 feet — three orange-and-white Ringsail mains deployed and disreefed! Beautiful sight.",
    highlight: true,
  },
  SPLASHDOWN: {
    speaker: "CAPCOM",
    text: "Splashdown in the Pacific! Welcome home, Apollo 11 — USS Hornet recovery helicopters inbound.",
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

/** Construct an authentic timestamped `CrewTapeEvent` for a Stage 5 TEI/Reentry/Splashdown milestone. */
export function buildReentryCrewCallout(
  id: ReentryMilestoneCalloutId,
  missionTimeSec: number,
  getSec: number
): CrewTapeEvent {
  const tpl = REENTRY_CALLOUT_TEMPLATES[id];
  return {
    id: `reentry-${id.toLowerCase()}`,
    missionTimeSec,
    getLabel: formatGetLabel(getSec),
    speaker: tpl.speaker,
    text: tpl.text,
    highlight: tpl.highlight,
  };
}

/** Ordered Apollo 11 TEI, Reentry & Splashdown historical voice callouts (in GET seconds). */
export const REENTRY_CREW_TAPE: readonly CrewTapeEvent[] = [
  buildReentryCrewCallout("LM_JETTISON", 487_242, 487_242),
  buildReentryCrewCallout("TEI_IGNITION", 487_422, 487_422),
  buildReentryCrewCallout("TEI_CUTOFF", 487_572, 487_572),
  buildReentryCrewCallout("TRANSEARTH_COAST", 487_620, 487_620),
  buildReentryCrewCallout("MCC_RETURN", 552_200, 552_200),
  buildReentryCrewCallout("SM_JETTISON", 701_285, 701_285),
  buildReentryCrewCallout("ENTRY_INTERFACE", 702_185, 702_185),
  buildReentryCrewCallout("ENTRY_BLACKOUT", 702_255, 702_255),
  buildReentryCrewCallout("BLACKOUT_EXIT", 702_445, 702_445),
  buildReentryCrewCallout("DROGUE_DEPLOY", 702_690, 702_690),
  buildReentryCrewCallout("MAIN_CHUTES", 702_755, 702_755),
  buildReentryCrewCallout("SPLASHDOWN", 703_115, 703_115),
];

/**
 * Look up the active historical Apollo 11 TEI, Reentry & Splashdown voice callout for a given
 * mission time (returns `null` outside `windowSec`).
 */
export function getActiveReentryCrewCallout(
  missionTimeSec: number,
  windowSec = 20
): CrewTapeEvent | null {
  return getActiveTapeEvent(REENTRY_CREW_TAPE, missionTimeSec, windowSec);
}
