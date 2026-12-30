/**
 * Semantic high-contrast non-monochrome vector palette for the Perilune
 * "Chimera" super-HD wireframe aesthetic.
 */

export type Rgba = readonly [number, number, number, number];
export type Rgb = readonly [number, number, number];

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
  /** Subtle cyan X-ray accent tint for stowed LM-5 Eagle inside Saturn V / S-IVB SLA. */
  lmStowedCyan: hexToRgba("#5ce1e6", 0.92),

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

  // Saturn V (SA-506) Launch Stack Structure
  svHullPrimary: hexToRgba("#eef5ff", 0.98),
  svHullSecondary: hexToRgba("#859ec2", 0.88),
  svHullDetail: hexToRgba("#587094", 0.78),
  svRollBandDark: hexToRgba("#364863", 0.9),
  svUsaRed: hexToRgba("#ff594f", 0.94),
  svUmbilicalTunnel: hexToRgba("#d9a959", 0.9),
  svIuCyan: hexToRgba("#38e8ff", 0.98),
  svLesAccent: hexToRgba("#ff6c47", 0.94),
  svEngineCold: hexToRgba("#93a9c8", 0.9),
  svEngineHot: hexToRgba("#ff943b", 0.98),
  svXray: hexToRgba("#334766", 0.14),

  // Saturn V Engine Plumes & Max-Q Aerodynamic Shimmer (HDR Bloom Emissive)
  f1PlumeCore: hexToRgba("#fff7df", 1.0),
  f1PlumeInner: hexToRgba("#ffca63", 0.94),
  f1PlumeOuter: hexToRgba("#ff7f24", 0.76),
  j2PlumeCore: hexToRgba("#e6fbff", 0.98),
  j2PlumeInner: hexToRgba("#52e5ff", 0.88),
  j2PlumeOuter: hexToRgba("#8b73ff", 0.72),
  maxQShockCyan: hexToRgba("#5ce8ff", 0.82),
  maxQShockAmber: hexToRgba("#ffb44c", 0.76),

  // KSC Launch Complex 39A, LUT & Curved Earth Horizon
  kscConcrete: hexToRgba("#4b6382", 0.88),
  kscMobileLauncher: hexToRgba("#8da6c8", 0.94),
  kscPedestal: hexToRgba("#6f8eb3", 0.94),
  kscFlameTrench: hexToRgba("#344963", 0.84),
  kscDeflectorRidge: hexToRgba("#ff9e3d", 0.92),
  kscLutRed: hexToRgba("#ff5e3a", 0.94),
  kscLutAmber: hexToRgba("#ff9e3d", 0.88),
  kscWhiteRoom: hexToRgba("#f0f7ff", 0.98),
  kscCrawlerway: hexToRgba("#3d5370", 0.74),
  kscCryoSphere: hexToRgba("#5ce1e6", 0.9),
  kscFuelTank: hexToRgba("#d9a959", 0.86),
  kscVabAccent: hexToRgba("#c8dcf5", 0.92),
  kscLccWindow: hexToRgba("#38e8ff", 0.86),
  kscCrawlerAmber: hexToRgba("#f5b84c", 0.92),
  kscVehicleHull: hexToRgba("#9ab5d6", 0.92),
  kscBeaconRed: hexToRgba("#ff4d42", 0.98),
  kscSearchlight: hexToRgba("#cce8ff", 0.24),
  kscDelugeMist: hexToRgba("#a8e8ff", 0.78),
  earthCoastline: hexToRgba("#3cc4a4", 0.88),
  earthLagoon: hexToRgba("#297a73", 0.65),
  earthGridNear: hexToRgba("#294d78", 0.66),
  earthGridFar: hexToRgba("#172845", 0.28),
  earthAzimuthTrack: hexToRgba("#38e8ff", 0.78),
  earthAtmoTropo: hexToRgba("#3ca8de", 0.56),
  earthAtmoStrato: hexToRgba("#2f7bc4", 0.52),
  earthAtmoKarman: hexToRgba("#5973eb", 0.64),
  earthParkingOrbit: hexToRgba("#32f59a", 0.86),
  earthLimbGlow: hexToRgba("#4d9cf5", 0.82),

  // CSM-107 Columbia & S-IVB/SLA Cislunar Stack Structure
  csmHullPrimary: hexToRgba("#eef6ff", 0.98),
  csmHullSecondary: hexToRgba("#8aa4c9", 0.88),
  csmHullDetail: hexToRgba("#5d789e", 0.78),
  csmRadiatorCyan: hexToRgba("#54d8f0", 0.86),
  csmHeatshieldAmber: hexToRgba("#d99a54", 0.9),
  csmHighGainGold: hexToRgba("#f2c66d", 0.94),
  csmSpsCold: hexToRgba("#9ab0cf", 0.92),
  csmSpsHot: hexToRgba("#ff8b3d", 0.98),
  csmDockingCyan: hexToRgba("#38e8ff", 0.96),
  csmXray: hexToRgba("#334766", 0.14),

  // Cislunar AJ10-137 SPS & SM RCS Plumes (HDR Bloom Emissive)
  spsPlumeCore: hexToRgba("#fff3db", 1.0),
  spsPlumeInner: hexToRgba("#ffb84d", 0.94),
  spsPlumeOuter: hexToRgba("#e8536a", 0.76),
  smRcsPlumeCore: hexToRgba("#f0fbff", 0.98),
  smRcsPlumeOuter: hexToRgba("#8ce6ff", 0.8),

  // Dual-Body Earth & Moon Cislunar Globes
  earthGlobeMeridian: hexToRgba("#2b6cb0", 0.72),
  earthGlobeEquator: hexToRgba("#48b8f0", 0.92),
  earthGlobeCoast: hexToRgba("#38c9a8", 0.82),
  earthGlobeLimb: hexToRgba("#5cb6ff", 0.88),
  earthGlobeXray: hexToRgba("#1c3659", 0.12),
  moonGlobeMeridian: hexToRgba("#8fa3bd", 0.68),
  moonGlobeEquator: hexToRgba("#d4b483", 0.86),
  moonGlobeCrater: hexToRgba("#e6b972", 0.92),
  moonGlobeLimb: hexToRgba("#c4d4e8", 0.82),
  moonGlobeXray: hexToRgba("#333e52", 0.11),

  // Cislunar Navigation Overlays
  periluneMarker: hexToRgba("#32f59a", 0.98),
  dockingSightline: hexToRgba("#38e8ff", 0.86),

  // Stage 5: CM-107 AVCOAT Heat Shield, Hypersonic Plasma Bow Shock & Wake
  cmHeatShieldCold: hexToRgba("#c98a4a", 0.92),
  cmHeatShieldWarm: hexToRgba("#ff8b2c", 0.96),
  cmHeatShieldHot: hexToRgba("#fff3cc", 1.0),
  plasmaBowAmber: hexToRgba("#ff962e", 0.88),
  plasmaBowCrimson: hexToRgba("#ff4638", 0.92),
  plasmaBowWhite: hexToRgba("#fff6e0", 1.0),
  plasmaWakeViolet: hexToRgba("#c86bff", 0.72),

  // Stage 5: Earth Landing System (ELS) Parachutes (Drogues & 25.4 m Ringsails)
  chuteRiser: hexToRgba("#c8dcf5", 0.86),
  chuteDrogue: hexToRgba("#ff9442", 0.94),
  chuteMainOrange: hexToRgba("#ff6633", 0.96),
  chuteMainWhite: hexToRgba("#f0f7ff", 0.96),

  // Stage 5: Pacific Ocean Recovery Grid & USS Hornet (CV-12)
  pacificOceanNear: hexToRgba("#2984ba", 0.72),
  pacificOceanFar: hexToRgba("#123052", 0.28),
  pacificWaveCrest: hexToRgba("#47c6eb", 0.64),
  hornetHull: hexToRgba("#8da8cc", 0.92),
  hornetDeck: hexToRgba("#d8e8ff", 0.96),
  hornetDeckAccent: hexToRgba("#ffb84d", 0.92),
  hornetBeacon: hexToRgba("#32f59a", 0.96),
  vecReentryLift: hexToRgba("#ffbe3b", 0.98),
} as const;

/** Precomputed RGB 3-tuples for Pass 2 X-Ray color overrides (zero per-frame allocations). */
export const XRAY_RGB: {
  readonly lm: Rgb;
  readonly terrain: Rgb;
  readonly saturnV: Rgb;
  readonly csm: Rgb;
  readonly earth: Rgb;
  readonly moon: Rgb;
  readonly stowedLm: Rgb;
} = {
  lm: [PALETTE.lmXray[0], PALETTE.lmXray[1], PALETTE.lmXray[2]],
  terrain: [PALETTE.terrainXray[0], PALETTE.terrainXray[1], PALETTE.terrainXray[2]],
  saturnV: [PALETTE.svXray[0], PALETTE.svXray[1], PALETTE.svXray[2]],
  csm: [PALETTE.csmXray[0], PALETTE.csmXray[1], PALETTE.csmXray[2]],
  earth: [PALETTE.earthGlobeXray[0], PALETTE.earthGlobeXray[1], PALETTE.earthGlobeXray[2]],
  moon: [PALETTE.moonGlobeXray[0], PALETTE.moonGlobeXray[1], PALETTE.moonGlobeXray[2]],
  stowedLm: [PALETTE.lmStowedCyan[0], PALETTE.lmStowedCyan[1], PALETTE.lmStowedCyan[2]],
};

/** Precomputed RGB 3-tuples for Pass 1 Fresnel grazing silhouette rims (zero per-frame allocations). */
export const RIM_RGB: {
  readonly vehicle: Rgb;
  readonly lm: Rgb;
  readonly earth: Rgb;
  readonly moon: Rgb;
  readonly lunarTerrain: Rgb;
  readonly ocean: Rgb;
  readonly kscPad: Rgb;
  readonly reentryHot: Rgb;
} = {
  vehicle: [0.36, 0.72, 0.98],
  lm: [0.46, 0.76, 0.96],
  earth: [0.28, 0.72, 1.0],
  moon: [0.68, 0.76, 0.88],
  lunarTerrain: [0.32, 0.56, 0.82],
  ocean: [0.22, 0.62, 0.88],
  kscPad: [0.44, 0.58, 0.76],
  reentryHot: [1.0, 0.44, 0.16],
};

/** Precomputed RGBA 4-tuples for Pass 3 dynamic GPU silhouette contours (zero per-frame allocations). */
export const SILHOUETTE_RGBA: {
  readonly vehicle: Rgba;
  readonly earth: Rgba;
  readonly moon: Rgba;
  readonly reentryHot: Rgba;
} = {
  vehicle: hexToRgba("#7cc8ff", 0.78),
  earth: hexToRgba("#5cb6ff", 0.76),
  moon: hexToRgba("#b8c8de", 0.64),
  reentryHot: hexToRgba("#ff7a33", 0.88),
};
