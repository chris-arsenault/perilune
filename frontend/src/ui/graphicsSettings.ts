/**
 * Pure UI state, persistence, and descriptive metadata for the 8-feature
 * Chimera HD rendering engine (`GraphicsSettings`).
 */

import {
  CLASSIC_GRAPHICS_SETTINGS,
  createDefaultGraphicsSettings,
  type GraphicsSettings,
} from "../contracts";

/** LocalStorage key for persisting user graphics preferences across sessions. */
export const GRAPHICS_STORAGE_KEY = "perilune.graphics.v1";

/** Aggregate graphics preset indicator for the GFX button & popover badge. */
export type GraphicsPresetMode = "ULTRA" | "CLASSIC" | "CUSTOM";

/** One-click A/B preset actions exposed in the GFX UI. */
export type GraphicsPresetChoice = "ULTRA" | "CLASSIC";

export interface GraphicsSettingItem {
  readonly key: keyof GraphicsSettings;
  readonly label: string;
  readonly subtitle: string;
  readonly showcase: string;
  readonly technique: string;
  readonly what: string;
  readonly offEffect: string;
}

/**
 * Ordered list of all 8 toggleable Chimera HD rendering upgrades.
 */
export const GRAPHICS_SETTING_ITEMS: readonly GraphicsSettingItem[] = [
  {
    key: "litSurfaces",
    label: "LIT SURFACES",
    subtitle: "Dark matte normals, Fresnel rims & solar relief",
    showcase: "All stages (Apollo 11 13.8° sun on Moon)",
    technique:
      "Per-fragment analytical vertex normals, grazing-angle Fresnel rim glow, directional solar shading, and blueprint-grade surface relief.",
    what: "Replaces flat black-void occluders with dark matte lit technical surfaces so curved hulls, spacecraft ribs, and lunar craters read in crisp 3D.",
    offEffect: "Hulls and planetary occluders revert to flat unlit dark-void silhouettes.",
  },
  {
    key: "dynamicLighting",
    label: "DYNAMIC LIGHT",
    subtitle: "Real-time engine plume & plasma hull spill light",
    showcase: "Launch F-1, Descent DPS & Entry Plasma",
    technique:
      "Real-time point & hemisphere spill light uniforms driven by active engine thrust, reentry AVCOAT plasma heat flux, and planetary albedo bounce.",
    what: "Casts live orange/cyan engine plume glow and incandescent plasma light onto nearby spacecraft hulls, launch structures, and lunar terrain.",
    offEffect: "Local dynamic spill lighting from engines, plasma, and surface bounce is disabled.",
  },
  {
    key: "rayMarchedAtmosphere",
    label: "ATMOSPHERE",
    subtitle: "Ray-marched Earth Rayleigh/Mie limb & Moon glow",
    showcase: "Cislunar 2-Body, EPO & Launch climb",
    technique:
      "Analytical single-scattering Rayleigh/Mie ray-marching across the Earth limb, warm sunset terminator scattering, and subtle lunar Earthshine rim.",
    what: "Renders Earth's glowing blue atmospheric halo, twilight terminator belt, and subtle lunar limb glow in orbital and cislunar views.",
    offEffect: "Planetary atmospheric scattering halos and terminator glow are hidden.",
  },
  {
    key: "rayTracedShadows",
    label: "RAY SHADOWS",
    subtitle: "Eclipse umbra/penumbra & grazing crater shadows",
    showcase: "Cislunar LOI/TEI & Tranquility craters",
    technique:
      "Analytical ray-sphere Sun-Earth/Moon umbra & penumbra eclipse intersections paired with grazing-sun lunar crater shadow casting.",
    what: "Casts crisp orbital eclipse shadows behind Earth and the Moon plus dramatic 13.8° Apollo 11 grazing shadows across Tranquility Base craters.",
    offEffect: "Analytical planetary eclipse umbra/penumbra and crater shadows are turned off.",
  },
  {
    key: "volumetricPlumes",
    label: "VOLUMETRIC FX",
    subtitle: "Ray-marched Mach diamonds, vacuum glow & bow shock",
    showcase: "Saturn V liftoff & Stage 5 reentry",
    technique:
      "Volumetric ray-marched shader cones synthesizing atmospheric F-1 shock/Mach diamonds, expanded vacuum J-2/SPS/DPS bell plumes, and hypersonic CM bow shock.",
    what: "Upgrades engine exhaust and reentry plasma from crisp wireframe cones into glowing volumetric Mach-diamond plumes and detached bow-shock sheaths.",
    offEffect: "Engine exhaust and reentry plasma fall back to classic crisp wireframe cones.",
  },
  {
    key: "silhouetteContours",
    label: "SILHOUETTES",
    subtitle: "View-dependent GPU outer contour ink edges",
    showcase: "Spacecraft close-ups & orbital globes",
    technique:
      "View-dependent GPU normal-facing silhouette edge detection and crease ink extraction across curved hulls, engine bells, parachutes, and planetary limbs.",
    what: "Draws razor-sharp view-dependent ink contours around curved spacecraft edges, nozzles, and globes so silhouettes pop cleanly from any orbit angle.",
    offEffect: "View-dependent GPU outer contour ink edges are disabled.",
  },
  {
    key: "proceduralSurfaceFx",
    label: "SURFACE FX",
    subtitle: "Shader iso-contours, LM dust spray, trench & ripples",
    showcase: "Pad 39A, Descent <30m & Pacific splash",
    technique:
      "Screen-space derivative (fwidth) infinite-resolution topographic iso-contours plus procedural flame-trench exhaust, lunar dust sheet spray, and Pacific ocean ripples.",
    what: "Adds razor-sharp shader-driven terrain/ocean contours and surface interaction FX at Pad 39A liftoff, below 30 m lunar hover, and Pacific splashdown.",
    offEffect:
      "Procedural shader iso-contours, pad flame trench, lunar dust spray, and ocean ripples are off.",
  },
  {
    key: "hdrFilmicBloom",
    label: "HDR BLOOM",
    subtitle: "RGBA16F AgX filmic tone map & 4-level Kawase bloom",
    showcase: "Liftoff ignition, J-2 & peak plasma",
    technique:
      "Full-scene RGBA16F floating-point HDR framebuffer with AgX/ACES filmic tone mapping and a 4-level Dual-Kawase optical bloom & subtle lens halo pass.",
    what: "Preserves intense highlights on F-1 ignition, glowing J-2 nozzles, and 2,700 K reentry plasma without clipping while wrapping hot vectors in optical bloom.",
    offEffect:
      "Renderer outputs standard LDR wireframe color without HDR filmic tone mapping or Dual-Kawase bloom.",
  },
] as const;

export const GRAPHICS_SETTING_MAP: Readonly<Record<keyof GraphicsSettings, GraphicsSettingItem>> =
  Object.fromEntries(GRAPHICS_SETTING_ITEMS.map((item) => [item.key, item])) as Record<
    keyof GraphicsSettings,
    GraphicsSettingItem
  >;

/**
 * Safely reads persisted `GraphicsSettings` from `localStorage`, merging onto
 * `createDefaultGraphicsSettings()` so missing or newly added keys always default to `true`.
 */
export function loadGraphicsSettings(): GraphicsSettings {
  const base = createDefaultGraphicsSettings();
  try {
    if (typeof window === "undefined" || !window.localStorage) {
      return base;
    }
    const raw = window.localStorage.getItem(GRAPHICS_STORAGE_KEY);
    if (!raw) {
      return base;
    }
    const parsed: unknown = JSON.parse(raw);
    if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
      return base;
    }
    const record = parsed as Record<string, unknown>;
    for (const item of GRAPHICS_SETTING_ITEMS) {
      const value = record[item.key];
      if (typeof value === "boolean") {
        base[item.key] = value;
      }
    }
    return base;
  } catch {
    return base;
  }
}

/** Safely persists `GraphicsSettings` to `localStorage`. */
export function saveGraphicsSettings(settings: GraphicsSettings): void {
  try {
    if (typeof window === "undefined" || !window.localStorage) {
      return;
    }
    window.localStorage.setItem(GRAPHICS_STORAGE_KEY, JSON.stringify(settings));
  } catch {
    // Storage unavailable (private mode / SSR / restricted sandbox) — ignore cleanly
  }
}

/** Counts how many of the 8 `GraphicsSettings` upgrades are currently enabled (`0..8`). */
export function countEnabledGraphicsSettings(settings: GraphicsSettings): number {
  let enabled = 0;
  for (const item of GRAPHICS_SETTING_ITEMS) {
    if (settings[item.key]) {
      enabled += 1;
    }
  }
  return enabled;
}

/**
 * Returns `"ULTRA"` when all 8 upgrades are enabled, `"CLASSIC"` when all 8 are disabled,
 * and `"CUSTOM"` for any mixed selection.
 */
export function getGraphicsPresetMode(settings: GraphicsSettings): GraphicsPresetMode {
  const enabled = countEnabledGraphicsSettings(settings);
  if (enabled === GRAPHICS_SETTING_ITEMS.length) {
    return "ULTRA";
  }
  if (enabled === 0) {
    return "CLASSIC";
  }
  return "CUSTOM";
}

/** Builds a fresh mutable `GraphicsSettings` object for either `"ULTRA"` or `"CLASSIC"`. */
export function createGraphicsSettingsForPreset(preset: GraphicsPresetChoice): GraphicsSettings {
  return preset === "ULTRA" ? createDefaultGraphicsSettings() : { ...CLASSIC_GRAPHICS_SETTINGS };
}
