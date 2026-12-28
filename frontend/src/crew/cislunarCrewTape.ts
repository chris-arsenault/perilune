/**
 * Authentic Apollo 11 Trans-Lunar Injection (TLI), Transposition/Docking/Extraction (TD&E),
 * Translunar Coast, and Lunar Orbit Insertion (LOI-1) air-to-ground voice callout timeline.
 *
 * Mission times (`missionTimeSec`) are measured in seconds elapsed since `TLI_FULL` `t = 0`
 * (`002:44:06` GET, `T-10 s` prior to historical S-IVB J-2 TLI ignition at `002:44:16` GET).
 */

import type { CrewTapeEvent } from "../contracts";
import { getActiveTapeEvent } from "./tapeLookup";

/** Ordered Apollo 11 Cislunar & LOI-1 historical voice callouts (Pre-TLI through Lunar Orbit). */
export const CISLUNAR_CREW_TAPE: readonly CrewTapeEvent[] = [
  {
    id: "cislunar-go-tli",
    missionTimeSec: 0,
    getLabel: "002:44:06",
    speaker: "CAPCOM",
    text: "Apollo 11, Houston. You are Go for TLI.",
    highlight: true,
  },
  {
    id: "cislunar-tli-ign",
    missionTimeSec: 10,
    getLabel: "002:44:16",
    speaker: "CDR",
    text: "Ignition! S-IVB J-2 burn underway — 225,000 pounds thrust.",
    highlight: true,
  },
  {
    id: "cislunar-tli-seco2",
    missionTimeSec: 291,
    getLabel: "002:48:57",
    speaker: "CAPCOM",
    text: "Cutoff! SECO-2 confirmed — outbound on translunar trajectory, 24,200 mph.",
    highlight: true,
  },
  {
    id: "cislunar-tde-sep",
    missionTimeSec: 300,
    getLabel: "002:49:06",
    speaker: "CDR",
    text: "CSM sep — SLA panels deployed, pitching 180 degrees for Eagle extraction.",
    highlight: true,
  },
  {
    id: "cislunar-tde-dock",
    missionTimeSec: 400,
    getLabel: "002:50:46",
    speaker: "CDR",
    text: "Capture latch confirmed — Columbia and Eagle hard-docked, backing out of S-IVB.",
    highlight: true,
  },
  {
    id: "cislunar-ptc-start",
    missionTimeSec: 460,
    getLabel: "002:51:46",
    speaker: "CDR",
    text: "Entering PTC barbecue roll — Earth receding, 73-hour coast to the Moon.",
    highlight: true,
  },
  {
    id: "cislunar-tde-preset-sep",
    missionTimeSec: 1_800,
    getLabel: "003:14:06",
    speaker: "CDR",
    text: "CSM sep — SLA panels deployed, lined up with Eagle in the S-IVB SLA for capture.",
    highlight: true,
  },
  {
    id: "cislunar-tde-preset-dock",
    missionTimeSec: 1_845,
    getLabel: "003:14:51",
    speaker: "CDR",
    text: "Capture latch confirmed — Columbia and Eagle hard-docked, extracting from S-IVB.",
    highlight: true,
  },
  {
    id: "cislunar-coast-mid",
    missionTimeSec: 129_600,
    getLabel: "038:44:06",
    speaker: "CDR",
    text: "PTC barbecue roll steady at 36 hours — Earth receding, coasting toward the Moon.",
    highlight: false,
  },
  {
    id: "cislunar-lunar-soi",
    missionTimeSec: 212_500,
    getLabel: "061:45:46",
    speaker: "CAPCOM",
    text: "Crossing lunar sphere of influence — Moon gravity now dominant.",
    highlight: true,
  },
  {
    id: "cislunar-farside-los",
    missionTimeSec: 267_078,
    getLabel: "076:55:24",
    speaker: "CAPCOM",
    text: "Passing behind the Moon — Loss of Signal with Houston. CMC P40 autonomous for LOI-1.",
    highlight: true,
  },
  {
    id: "cislunar-loi-ign",
    missionTimeSec: 267_732,
    getLabel: "077:06:18",
    speaker: "CDR",
    text: "SPS ignition behind the Moon — 6-minute retrograde capture burn.",
    highlight: true,
  },
  {
    id: "cislunar-loi-seco",
    missionTimeSec: 268_100,
    getLabel: "077:12:26",
    speaker: "CDR",
    text: "SECO — Lunar orbit achieved! Hello Houston, Apollo 11 — we're in orbit around the Moon.",
    highlight: true,
  },
];

/**
 * Look up the active historical Apollo 11 cislunar voice callout for a given mission
 * elapsed time (returns the most recent callout within `windowSec` seconds of its
 * timestamp, or `null` if none active).
 */
export function getActiveCislunarCrewCallout(
  missionTimeSec: number,
  windowSec = 20
): CrewTapeEvent | null {
  return getActiveTapeEvent(CISLUNAR_CREW_TAPE, missionTimeSec, windowSec);
}

/** Dynamic milestone identifier for authentic Apollo 11 continuous-mission crew callouts. */
export type ContinuousMilestoneCalloutId =
  | "EPO_COAST"
  | "TLI_GO"
  | "TLI_IGNITION"
  | "TLI_SECO2"
  | "TDE_SEP"
  | "TDE_DOCK"
  | "TRANSLUNAR_COAST"
  | "MCC2_BURN"
  | "LUNAR_SOI"
  | "FARSIDE_LOS"
  | "LOI1_IGNITION"
  | "LOI1_SECO"
  | "LOI2_BURN"
  | "LM_UNDOCKING"
  | "GEAR_DEPLOYED"
  | "DOI_IGNITION"
  | "DOI_COAST";

const CONTINUOUS_CALLOUT_TEMPLATES: Readonly<
  Record<
    ContinuousMilestoneCalloutId,
    {
      readonly speaker: CrewTapeEvent["speaker"];
      readonly text: string;
      readonly highlight: boolean;
    }
  >
> = {
  EPO_COAST: {
    speaker: "CAPCOM",
    text: "Apollo 11, Houston. Earth Parking Orbit confirmed — preparing S-IVB restart for TLI.",
    highlight: true,
  },
  TLI_GO: {
    speaker: "CAPCOM",
    text: "Apollo 11, Houston. You are Go for TLI.",
    highlight: true,
  },
  TLI_IGNITION: {
    speaker: "CDR",
    text: "Ignition! S-IVB J-2 burn underway — 225,000 pounds thrust, pushing out of Earth orbit.",
    highlight: true,
  },
  TLI_SECO2: {
    speaker: "CAPCOM",
    text: "Cutoff! SECO-2 confirmed — outbound on translunar trajectory, 24,200 mph.",
    highlight: true,
  },
  TDE_SEP: {
    speaker: "CDR",
    text: "CSM sep — SLA panels deployed, pitching 180 degrees for Eagle extraction.",
    highlight: true,
  },
  TDE_DOCK: {
    speaker: "CDR",
    text: "Capture latch confirmed — Columbia and Eagle hard-docked, extracting from S-IVB.",
    highlight: true,
  },
  TRANSLUNAR_COAST: {
    speaker: "CDR",
    text: "Entering PTC barbecue roll — Earth receding, coasting toward the Moon.",
    highlight: true,
  },
  MCC2_BURN: {
    speaker: "CDR",
    text: "SPS ignition for Midcourse Correction 2 — trimming corridor onto 60-mile lunar perilune.",
    highlight: true,
  },
  LUNAR_SOI: {
    speaker: "CAPCOM",
    text: "Crossing lunar sphere of influence — Moon gravity now dominant.",
    highlight: true,
  },
  FARSIDE_LOS: {
    speaker: "CAPCOM",
    text: "Passing behind the Moon — Loss of Signal with Houston. CMC P40 autonomous for LOI-1.",
    highlight: true,
  },
  LOI1_IGNITION: {
    speaker: "CDR",
    text: "SPS ignition behind the Moon — 6-minute retrograde lunar orbit capture burn.",
    highlight: true,
  },
  LOI1_SECO: {
    speaker: "CDR",
    text: "SECO — Lunar orbit achieved! Hello Houston, Apollo 11 — we're in orbit around the Moon.",
    highlight: true,
  },
  LOI2_BURN: {
    speaker: "CDR",
    text: "LOI-2 circularization burn underway — aligning 60 by 60 mile orbit over Sea of Tranquility.",
    highlight: true,
  },
  LM_UNDOCKING: {
    speaker: "CDR",
    text: "The Eagle has wings! Columbia and Eagle undocked — deploying landing gear.",
    highlight: true,
  },
  GEAR_DEPLOYED: {
    speaker: "LMP",
    text: "Landing gear deployed and downlocked — all four footpads verified. Ready for DOI.",
    highlight: true,
  },
  DOI_IGNITION: {
    speaker: "CDR",
    text: "DOI ignition — Descent Propulsion System retrograde burn targeting 50,000-foot perilune.",
    highlight: true,
  },
  DOI_COAST: {
    speaker: "CAPCOM",
    text: "DOI cutoff confirmed — Eagle descending to 50,000 feet for Powered Descent Initiation.",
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

/** Construct an authentic timestamped `CrewTapeEvent` for a dynamically triggered continuous-mission milestone. */
export function buildContinuousCrewCallout(
  id: ContinuousMilestoneCalloutId,
  missionTimeSec: number,
  getSec: number
): CrewTapeEvent {
  const tpl = CONTINUOUS_CALLOUT_TEMPLATES[id];
  return {
    id: `cont-${id.toLowerCase()}`,
    missionTimeSec,
    getLabel: formatGetLabel(getSec),
    speaker: tpl.speaker,
    text: tpl.text,
    highlight: tpl.highlight,
  };
}
