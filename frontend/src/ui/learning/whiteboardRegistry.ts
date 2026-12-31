import type { ObservatorySnapshot } from "../../contracts";

export const WHITEBOARD_MODULES = [
  { id: "mission", numberLabel: "01", title: "Mission & Stack" },
  { id: "agc", numberLabel: "02", title: "AGC & Info Flow" },
  { id: "rendezvous", numberLabel: "03", title: "Orbits & Rendezvous" },
  { id: "reentry", numberLabel: "04", title: "Reentry Corridor" },
] as const;
export type WhiteboardModuleId = (typeof WHITEBOARD_MODULES)[number]["id"];
export function getWhiteboardModule(id: WhiteboardModuleId) {
  return WHITEBOARD_MODULES.find((mod) => mod.id === id)!;
}

/**
 * Recommend the whiteboard module most relevant to the live simulation telemetry.
 * Surfaces Module 02 (`agc`) immediately on any active DSKY alarm or Executive overload
 * (>= 85% CPU load), otherwise maps cleanly from the active mission leg.
 */
export function recommendWhiteboardModuleForSnapshot(
  snapshot: ObservatorySnapshot | null
): WhiteboardModuleId {
  if (!snapshot) {
    return "mission";
  }

  const alarmCode = snapshot.agc.dsky.alarmCode;
  const execLoadPct = snapshot.agc.execLoadPct;
  if (
    (alarmCode !== null && Number.isFinite(alarmCode)) ||
    (Number.isFinite(execLoadPct) && execLoadPct >= 85)
  ) {
    return "agc";
  }

  switch (snapshot.stage.id) {
    case "LAUNCH_TLI":
    case "CISLUNAR_LOI":
      return "mission";
    case "POWERED_DESCENT":
      return "agc";
    case "LUNAR_ASCENT_RENDEZVOUS":
      return "rendezvous";
    case "TEI_REENTRY_SPLASHDOWN":
      return "reentry";
  }
}
