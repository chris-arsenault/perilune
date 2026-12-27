/** Choices and status colours shared by the desktop top bar and the phone controls. */

import type {
  CameraMode,
  GuidancePhase,
  RenderOverlayFlags,
  SimScenarioPreset,
  VehicleState6Dof,
} from "../contracts";

type StatusTone = "cyan" | "amber" | "emerald" | "crimson" | "muted";

export const PRESETS: readonly SimScenarioPreset[] = [
  "PDI_FULL",
  "ALARM_1202",
  "HIGH_GATE_P64",
  "LOW_GATE_P66",
  "FINAL_HOVER",
];

export const TIME_SCALES: readonly number[] = [0.25, 1, 2, 4, 8, 16];

export function formatAutoScale(scale: number): string {
  if (!Number.isFinite(scale) || scale <= 0) {
    return "1×";
  }
  const rounded = Math.round(scale);
  if (Math.abs(scale - rounded) < 0.05) {
    return `${rounded}×`;
  }
  if (scale < 1) {
    return `${Number(scale.toFixed(2))}×`;
  }
  return `${Number(scale.toFixed(1))}×`;
}

export const CAMERAS: readonly { mode: CameraMode; label: string; keyHint: string }[] = [
  { mode: "CHASE_ORBIT", label: "CHASE", keyHint: "1" },
  { mode: "COCKPIT_LPD", label: "LPD", keyHint: "2" },
  { mode: "SURFACE_TRACK", label: "SURFACE", keyHint: "3" },
  { mode: "RADAR_BEAM", label: "RADAR", keyHint: "4" },
  { mode: "FREE_ORBIT", label: "ORBIT", keyHint: "5" },
];

export const OVERLAY_ITEMS: readonly { key: keyof RenderOverlayFlags; label: string }[] = [
  { key: "terrainContours", label: "Terrain Contours" },
  { key: "craterLabels", label: "Crater Markers" },
  { key: "radarBeams", label: "Landing Radar Beams" },
  { key: "velocityVectors", label: "Vel / Accel Vectors" },
  { key: "thrustAndRcsPlumes", label: "DPS & RCS Plumes" },
  { key: "trajectoryRibbon", label: "Flight Path Ribbon" },
  { key: "predictedPath", label: "Predicted Klumpp Arc" },
  { key: "lpdReticle", label: "LPD Window Reticle" },
  { key: "contactProbes", label: "Contact Probes" },
  { key: "starfield", label: "Inertial Starfield" },
  { key: "bloomGlow", label: "HDR Vector Bloom" },
];

export function touchdownStatusTone(status: VehicleState6Dof["touchdownStatus"]): StatusTone {
  switch (status) {
    case "LANDED_NOMINAL":
      return "emerald";
    case "CONTACT_LIGHT":
      return "cyan";
    case "LANDED_HARD":
      return "amber";
    case "CRASHED":
    case "ABORTED":
      return "crimson";
    default:
      return "muted";
  }
}

export function guidancePhaseTone(phase: GuidancePhase): StatusTone {
  switch (phase) {
    case "P68_LANDED":
    case "EARTH_ORBIT":
      return "emerald";
    case "ABORT":
      return "crimson";
    case "P66_TERMINAL":
      return "amber";
    case "PRE_LAUNCH":
      return "muted";
    default:
      return "cyan";
  }
}
