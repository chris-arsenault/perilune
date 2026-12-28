import {
  RAD_TO_DEG,
  type ControlMode,
  type GuidancePhase,
  type SimScenarioPreset,
  type TouchdownStatus,
} from "../contracts";

/** Guard against NaN / Infinity before formatting or projecting into SVG coordinates. */
export function safeFinite(value: number, fallback = 0): number {
  return Number.isFinite(value) ? value : fallback;
}

/**
 * Format a non-negative integer as a zero-padded octal string.
 * Masks to 15 bits by default when `width === 5`, or 16 bits when `width === 6`.
 */
export function formatOctal(value: number, width = 5): string {
  const clean = Math.trunc(safeFinite(value, 0));
  const mask = width >= 6 ? 0o177777 : width === 5 ? 0o77777 : (1 << (width * 3)) - 1;
  const masked = clean & mask;
  return masked.toString(8).padStart(width, "0");
}

/**
 * Convert a 15-bit Block II AGC ones'-complement word (`0o00000`..`0o77777`)
 * to its signed JavaScript integer equivalent (`-16383`..`+16383`).
 * Note: `-0` (`0o77777`) returns `0` for clean display.
 */
export function agc15ToSigned(word: number): number {
  const w = Math.trunc(safeFinite(word, 0)) & 0o77777;
  if (w === 0o77777) {
    return 0;
  }
  if ((w & 0o40000) !== 0) {
    return -(~w & 0o77777);
  }
  return w;
}

/**
 * Convert a 16-bit Block II AGC internal register (`A` or `Q`) to signed value
 * and overflow indicator (`+1` positive overflow, `-1` negative overflow, `0` normal).
 */
export function decodeAgc16(reg: number): { signed: number; overflow: -1 | 0 | 1 } {
  const w = Math.trunc(safeFinite(reg, 0)) & 0o177777;
  const bit16 = (w >> 15) & 1;
  const bit15 = (w >> 14) & 1;
  let overflow: -1 | 0 | 1 = 0;
  if (bit16 === 0 && bit15 === 1) {
    overflow = 1;
  } else if (bit16 === 1 && bit15 === 0) {
    overflow = -1;
  }
  if (w === 0o177777) {
    return { signed: 0, overflow };
  }
  const signed = bit16 === 1 ? -(~w & 0o177777) : w;
  return { signed, overflow };
}

/**
 * Format Apollo 11 Ground Elapsed Time (seconds) as `HHH:MM:SS`
 * (e.g., `369185` -> `"102:33:05"`).
 */
export function formatGet(getSec: number): string {
  if (!Number.isFinite(getSec) || getSec < 0) {
    return "---:--:--";
  }
  const totalSec = Math.floor(getSec);
  const hours = Math.floor(totalSec / 3600);
  const minutes = Math.floor((totalSec % 3600) / 60);
  const seconds = totalSec % 60;
  const hStr = String(hours).padStart(3, "0");
  const mStr = String(minutes).padStart(2, "0");
  const sStr = String(seconds).padStart(2, "0");
  return `${hStr}:${mStr}:${sStr}`;
}

/**
 * Format Mission Elapsed Time relative to PDI as `T+MM:SS.t` or `T-MM:SS.t`.
 */
export function formatMet(missionTimeSec: number): string {
  if (!Number.isFinite(missionTimeSec)) {
    return "T+--:--.-";
  }
  const sign = missionTimeSec < 0 ? "-" : "+";
  const abs = Math.abs(missionTimeSec);
  const mins = Math.floor(abs / 60);
  const secs = Math.floor(abs % 60);
  const tenths = Math.floor((abs - Math.floor(abs)) * 10);
  return `T${sign}${String(mins).padStart(2, "0")}:${String(secs).padStart(2, "0")}.${tenths}`;
}

/** Format a signed decimal number with explicit `+`/`-` sign and fixed decimals. */
export function formatSigned(value: number, decimals = 1): string {
  const v = safeFinite(value, 0);
  const prefix = v >= 0 ? "+" : "-";
  return `${prefix}${Math.abs(v).toFixed(decimals)}`;
}

/** Format distance in meters or kilometers cleanly for high-altitude to hover scales. */
export function formatDistance(meters: number): string {
  const m = safeFinite(meters, 0);
  const abs = Math.abs(m);
  if (abs >= 10_000) {
    return `${(m / 1000).toFixed(2)} km`;
  }
  if (abs >= 1_000) {
    return `${(m / 1000).toFixed(3)} km`;
  }
  if (abs >= 100) {
    return `${m.toFixed(1)} m`;
  }
  return `${m.toFixed(2)} m`;
}

/** Format speed in m/s with adaptive precision for orbital braking vs final touchdown. */
export function formatSpeed(mps: number, signed = false): string {
  const v = safeFinite(mps, 0);
  const abs = Math.abs(v);
  const decimals = abs >= 100 ? 1 : 2;
  const num = signed ? formatSigned(v, decimals) : v.toFixed(decimals);
  return `${num} m/s`;
}

/** Split formatted rocket thrust into `{ value, unit }` parts, auto-scaling between kN and MN. */
export function formatThrustParts(thrustN: number): { value: string; unit: "MN" | "kN" } {
  const kn = Math.max(0, safeFinite(thrustN, 0)) / 1000;
  if (kn >= 1_000) {
    const mn = kn / 1000;
    return { value: mn.toFixed(mn >= 10 ? 1 : 2), unit: "MN" };
  }
  return { value: kn.toFixed(1), unit: "kN" };
}

/** Format rocket thrust magnitude in SI units, automatically switching between kN and MN. */
export function formatThrust(thrustN: number): string {
  const { value, unit } = formatThrustParts(thrustN);
  return `${value} ${unit}`;
}

/** Format spacecraft mass in SI units, automatically switching between kg and metric tonnes (`t`). */
export function formatMass(massKg: number): string {
  const kg = Math.max(0, safeFinite(massKg, 0));
  if (kg >= 100_000) {
    return `${(kg / 1000).toFixed(1)} t`;
  }
  return `${kg.toFixed(kg >= 1_000 ? 0 : 1)} kg`;
}

/** Format radians as signed degrees. */
export function formatRadAsDeg(rad: number, decimals = 1): string {
  return `${formatSigned(safeFinite(rad, 0) * RAD_TO_DEG, decimals)}°`;
}

/** Human-readable Mission Phase pill label. */
export function formatPhaseLabel(phase: GuidancePhase): string {
  switch (phase) {
    case "PRE_PDI":
      return "PRE-PDI";
    case "P63_BRAKING":
      return "P63 BRAKING";
    case "P64_APPROACH":
      return "P64 APPROACH";
    case "P65_AUTO_LAND":
      return "P65 AUTO LAND";
    case "P66_TERMINAL":
      return "P66 TERMINAL";
    case "P68_LANDED":
      return "P68 LANDED";
    case "ABORT":
      return "P70/71 ABORT";
    case "PRE_LAUNCH":
      return "PRE-LAUNCH";
    case "S1C_BOOST":
      return "S-IC BOOST";
    case "S2_BOOST":
      return "S-II BOOST";
    case "S4B_BOOST":
      return "S-IVB BOOST";
    case "EARTH_ORBIT":
      return "EARTH ORBIT";
    case "TLI_BURN":
      return "TLI BURN";
    case "TDE_DOCKING":
      return "TD&E DOCKING";
    case "TRANSLUNAR_COAST":
      return "TRANSLUNAR";
    case "MCC_BURN":
      return "MCC BURN";
    case "LOI_BURN":
      return "LOI-1 BURN";
    case "LUNAR_ORBIT":
      return "LUNAR ORBIT";
    case "LM_UNDOCKING":
      return "LM UNDOCKING";
    case "DOI_BURN":
      return "DOI BURN";
    case "SURFACE_STAY":
      return "SURFACE STAY";
    case "ASCENT_BURN":
      return "P12 ASCENT";
    case "ASCENT_ORBIT":
      return "ASCENT ORBIT";
    case "CSI_BURN":
      return "CSI BURN";
    case "CDH_BURN":
      return "CDH BURN";
    case "TPI_BURN":
      return "TPI BURN";
    case "TPF_BRAKING":
      return "TPF BRAKING";
    case "LUNAR_DOCKING":
      return "LM DOCKING";
    case "DOCKED_LUNAR_ORBIT":
      return "DOCKED ORBIT";
    case "LM_JETTISON":
      return "LM JETTISON";
    case "TEI_BURN":
      return "TEI BURN";
    case "TRANSEARTH_COAST":
      return "TRANSEARTH";
    case "MCC_RETURN_BURN":
      return "RETURN MCC";
    case "SM_JETTISON":
      return "SM JETTISON";
    case "ENTRY_INTERFACE":
      return "ENTRY EI";
    case "ENTRY_PLASMA":
      return "ENTRY PLASMA";
    case "DROGUE_DEPLOY":
      return "DROGUE CHUTES";
    case "MAIN_CHUTES":
      return "MAIN CHUTES";
    case "SPLASHDOWN":
      return "SPLASHDOWN";
  }
}

/** Human-readable Touchdown Status badge text. */
export function formatTouchdownStatus(status: TouchdownStatus): string {
  switch (status) {
    case "IN_FLIGHT":
      return "IN FLIGHT";
    case "CONTACT_LIGHT":
      return "CONTACT LIGHT";
    case "LANDED_NOMINAL":
      return "LANDED NOMINAL";
    case "LANDED_HARD":
      return "LANDED HARD";
    case "CRASHED":
      return "CRASHED";
    case "ABORTED":
      return "ABORTED";
  }
}

/** Compact label for Scenario Preset buttons. */
export function formatPresetLabel(preset: SimScenarioPreset): string {
  switch (preset) {
    case "PDI_FULL":
      return "PDI FULL";
    case "ALARM_1202":
      return "1202 ALARM";
    case "HIGH_GATE_P64":
      return "HIGH GATE";
    case "LOW_GATE_P66":
      return "LOW GATE";
    case "FINAL_HOVER":
      return "HOVER";
    case "LAUNCH_FULL":
      return "LAUNCH";
    case "MAX_Q":
      return "MAX-Q";
    case "STAGING_S1C":
      return "S-IC SEP";
    case "SII_BURN":
      return "S-II BURN";
    case "ORBIT_INSERT":
      return "ORBIT INS";
    case "TLI_FULL":
      return "TLI FULL";
    case "TLI_BURN":
      return "TLI BURN";
    case "TDE_DOCKING":
      return "TD&E";
    case "TRANSLUNAR_COAST":
      return "COAST";
    case "LOI_BURN":
      return "LOI-1";
    case "FULL_MISSION":
      return "FULL MISSION";
    case "LUNAR_ORBIT_DOI":
      return "LUNAR DOI";
    case "ASCENT_FULL":
      return "ASCENT FULL";
    case "ASCENT_LIFTOFF":
      return "LIFTOFF";
    case "CSI_BURN":
      return "CSI BURN";
    case "TPI_RENDEZVOUS":
      return "TPI RNDZ";
    case "LUNAR_DOCKING":
      return "DOCKING";
    case "TEI_FULL":
      return "TEI FULL";
    case "TRANSEARTH_COAST":
      return "TEC COAST";
    case "SM_JETTISON":
      return "SM JETT";
    case "ENTRY_INTERFACE":
      return "ENTRY EI";
    case "CHUTES_SPLASHDOWN":
      return "CHUTES";
  }
}

/** Compact label for Control Mode buttons. */
export function formatControlMode(mode: ControlMode): string {
  switch (mode) {
    case "PGNS_AUTO":
      return "PGNS AUTO";
    case "P66_ROD":
      return "P66 ROD";
    case "PGNS_ATT_HOLD":
      return "ATT HOLD";
    case "MANUAL_DIRECT":
      return "MANUAL";
  }
}
