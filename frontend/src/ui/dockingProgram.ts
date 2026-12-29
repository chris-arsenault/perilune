import type { ObservatorySnapshot } from "../contracts";

/**
 * Program on Columbia's DSKY while the docking controls are of use: from the end of translunar
 * injection until Eagle is out of the S-IVB. Otherwise `undefined`.
 */
export function dockingProgram(snapshot: ObservatorySnapshot | null): string | undefined {
  if (snapshot?.phase !== "TDE_DOCKING") return undefined;
  return snapshot.cislunar?.stackConfig === "CSM_LM_DOCKED" ? undefined : snapshot.agc.dsky.prog;
}
