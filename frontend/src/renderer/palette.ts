/**
 * Semantic high-contrast non-monochrome vector palette for the Perilune
 * "Chimera" super-HD wireframe aesthetic.
 */

export type Rgba = readonly [number, number, number, number];

export function hexToRgba(hex: string, alpha = 1): Rgba {
  const clean = hex.startsWith("#") ? hex.slice(1) : hex;
  const value = Number.parseInt(clean, 16);
  const r = ((value >> 16) & 0xff) / 255;
  const g = ((value >> 8) & 0xff) / 255;
  const b = (value & 0xff) / 255;
  return [r, g, b, alpha];
}

export function withAlpha(color: Rgba, alpha: number): Rgba {
  return [color[0], color[1], color[2], alpha];
}

export const PALETTE = {
  /** Matte deep-space void for background clear & Pass 1 solid depth occluder. */
  voidBg: hexToRgba("#05070b", 1.0),

  // LM-5 Eagle Spacecraft Structure
  lmPrimary: hexToRgba("#eef4ff", 0.98),
  lmSecondary: hexToRgba("#7d93b5", 0.88),
  lmDetail: hexToRgba("#5c7499", 0.78),
  lmXray: hexToRgba("#334563", 0.14),
  lmWindowFrame: hexToRgba("#d7e8ff", 0.96),
  lmFoilRib: hexToRgba("#c8a96e", 0.72),
  lmTankOutline: hexToRgba("#4a6285", 0.42),
  lmTankFill: hexToRgba("#5ce1e6", 0.78),
  lmNozzleCold: hexToRgba("#94a9c9", 0.9),
  lmNozzleHot: hexToRgba("#ff8c38", 0.96),
  lmProbeIdle: hexToRgba("#7d93b5", 0.82),
  lmProbeContact: hexToRgba("#32f59a", 1.0),

  // Tranquility Base Terrain & Hazards
  terrainGrid: hexToRgba("#1d2e47", 0.5),
  terrainMinorContour: hexToRgba("#243957", 0.72),
  terrainMajorContour: hexToRgba("#2c4466", 0.92),
  terrainCraterRim: hexToRgba("#4f7aa8", 0.95),
  terrainHazardAmber: hexToRgba("#ff9e2c", 0.85),
  terrainHazardCrimson: hexToRgba("#ff4d4d", 0.9),
  terrainXray: hexToRgba("#263852", 0.08),
  horizonArc: hexToRgba("#3d5a80", 0.65),

  // Regional Mare Tranquillitatis Sculpted Geography (distance-faded cyan-slate -> indigo-slate)
  regionalTopoNear: hexToRgba("#386b91", 0.82),
  regionalTopoMid: hexToRgba("#243e61", 0.58),
  regionalTopoFar: hexToRgba("#182542", 0.24),
  regionalCraterRimNear: hexToRgba("#5ca6d6", 0.94),
  regionalCraterRimFar: hexToRgba("#2a426e", 0.36),
  regionalTerrace: hexToRgba("#38658c", 0.62),
  regionalRidgeCrest: hexToRgba("#4b82ad", 0.76),
  horizonLimbGlow: hexToRgba("#4e84b8", 0.72),

  // Landing Sites & Reticles
  targetNominal: hexToRgba("#7d93b5", 0.85),
  targetActual: hexToRgba("#32f59a", 0.95),
  targetLpd: hexToRgba("#38e8ff", 1.0),

  // Propulsion Plumes (HDR Bloom Emissive)
  dpsPlumeCore: hexToRgba("#fff3d6", 0.98),
  dpsPlumeInner: hexToRgba("#ffc46b", 0.9),
  dpsPlumeOuter: hexToRgba("#ff9e2c", 0.72),
  rcsPlumeCore: hexToRgba("#fff3d6", 0.96),
  rcsPlumeOuter: hexToRgba("#ff9e2c", 0.78),

  // 4-Beam Landing Radar
  radarRange: hexToRgba("#32f59a", 0.95),
  radarDoppler: hexToRgba("#38e8ff", 0.9),
  radarSearch: hexToRgba("#38e8ff", 0.28),

  // Physics & Guidance Vectors
  vecVelocity: hexToRgba("#38e8ff", 0.98),
  vecCommandedThrust: hexToRgba("#a78bfa", 0.98),
  vecGravity: hexToRgba("#64748b", 0.88),
  vecCgMarker: hexToRgba("#fbbf24", 0.95),

  // Trajectory & Predicted Path
  trajHistoryStart: hexToRgba("#2a4a66", 0.25),
  trajHistoryEnd: hexToRgba("#5db8d6", 0.9),
  trajPredicted: hexToRgba("#38e8ff", 0.95),
  lpdSightline: hexToRgba("#38e8ff", 0.55),
  lpdScale: hexToRgba("#38e8ff", 0.92),
  lpdActiveMark: hexToRgba("#32f59a", 1.0),
} as const;
