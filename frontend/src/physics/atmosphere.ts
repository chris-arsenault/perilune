/**
 * Authentic US Standard Atmosphere 1976 (COESA / USSA76), Cape Canaveral upper-altitude
 * jet-stream wind profile, and Saturn V (SA-506) transonic aerodynamics & instrumentation
 * aerodynamic asymmetry model.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 * Strict SI units throughout (m, kg, s, rad, N, N*m, Pa, K).
 */

import {
  SATURN_V_GEOMETRY,
  STANDARD_G0,
  ZERO_VEC3,
  type AtmosphereSample,
  type SaturnVStageIndex,
  type Vec3,
} from "../contracts";
import { clamp, lerp } from "./vecMath";

// ---------------------------------------------------------------------------
// US Standard Atmosphere 1976 (USSA76) Constants & Layer Table
// ---------------------------------------------------------------------------

/** Universal gas constant in US-76 (J / (mol * K)). */
const R_STAR = 8.31432;

/** Mean molecular weight of sea-level dry air in US-76 (kg / mol). */
const M0_AIR = 0.0289644;

/** Specific gas constant for dry air `R* / M0` (J / (kg * K)). */
export const AIR_GAS_CONSTANT_J_PER_KG_K = R_STAR / M0_AIR;

/** Ratio of specific heats `cp / cv` for diatomic dry air. */
export const AIR_GAMMA = 1.4;

/** Standard sea-level static pressure (Pa). */
export const SEA_LEVEL_PRESSURE_PA = 101_325;

/** Standard sea-level temperature (K). */
export const SEA_LEVEL_TEMPERATURE_K = 288.15;

/** Standard sea-level density (kg / m^3). */
export const SEA_LEVEL_DENSITY_KG_M3 =
  SEA_LEVEL_PRESSURE_PA / (AIR_GAS_CONSTANT_J_PER_KG_K * SEA_LEVEL_TEMPERATURE_K);

/** Effective Earth radius used by US-76 for geometric <-> geopotential conversion (m). */
const US76_EARTH_RADIUS_M = 6_356_766;

/** Geometric upper boundary of the 7-layer homosphere (Mesopause, m). */
export const US76_MESOPAUSE_GEOMETRIC_M = 86_000;

/** Geometric altitude above which thermosphere density & pressure smoothly reach zero (m). */
export const ATMOSPHERE_VACUUM_CUTOFF_M = 200_000;

interface Us76Layer {
  /** Base geopotential altitude `H_b` (m). */
  readonly hBaseM: number;
  /** Base kinetic temperature `T_b` (K). */
  readonly tBaseK: number;
  /** Geopotential temperature lapse rate `L_b` (K / m). */
  readonly lapseKPerM: number;
  /** Base static pressure `P_b` (Pa). */
  readonly pBasePa: number;
}

/**
 * Exact 7-layer US Standard Atmosphere 1976 geopotential specification (0 to 84,852 m
 * geopotential = 0 to 86,000 m geometric). Base pressures are chained analytically from
 * sea level `101,325 Pa` so every layer interface is C0-continuous to float64 precision.
 */
function buildUs76Layers(): readonly Us76Layer[] {
  const defs: readonly { hBaseM: number; tBaseK: number; lapseKPerM: number }[] = [
    { hBaseM: 0, tBaseK: 288.15, lapseKPerM: -0.0065 }, // 0: Troposphere (0..11 km)
    { hBaseM: 11_000, tBaseK: 216.65, lapseKPerM: 0.0 }, // 1: Tropopause (11..20 km)
    { hBaseM: 20_000, tBaseK: 216.65, lapseKPerM: 0.001 }, // 2: Stratosphere I (20..32 km)
    { hBaseM: 32_000, tBaseK: 228.65, lapseKPerM: 0.0028 }, // 3: Stratosphere II (32..47 km)
    { hBaseM: 47_000, tBaseK: 270.65, lapseKPerM: 0.0 }, // 4: Stratopause (47..51 km)
    { hBaseM: 51_000, tBaseK: 270.65, lapseKPerM: -0.0028 }, // 5: Mesosphere I (51..71 km)
    { hBaseM: 71_000, tBaseK: 214.65, lapseKPerM: -0.002 }, // 6: Mesosphere II (71..84.852 km)
  ];

  const layers: Us76Layer[] = [];
  let p = SEA_LEVEL_PRESSURE_PA;

  for (let i = 0; i < defs.length; i++) {
    const def = defs[i];
    layers.push({
      hBaseM: def.hBaseM,
      tBaseK: def.tBaseK,
      lapseKPerM: def.lapseKPerM,
      pBasePa: p,
    });
    if (i + 1 < defs.length) {
      const dh = defs[i + 1].hBaseM - def.hBaseM;
      if (Math.abs(def.lapseKPerM) < 1e-12) {
        p = p * Math.exp((-STANDARD_G0 * dh) / (AIR_GAS_CONSTANT_J_PER_KG_K * def.tBaseK));
      } else {
        const tNext = def.tBaseK + def.lapseKPerM * dh;
        const exp = -STANDARD_G0 / (AIR_GAS_CONSTANT_J_PER_KG_K * def.lapseKPerM);
        p = p * Math.pow(tNext / def.tBaseK, exp);
      }
    }
  }
  return layers;
}

const US76_LAYERS: readonly Us76Layer[] = buildUs76Layers();

/** Convert geometric altitude `z` (m) to US-76 geopotential altitude `H` (m). */
function geometricToGeopotentialM(zM: number): number {
  const denom = US76_EARTH_RADIUS_M + zM;
  if (denom <= 1) return zM;
  return (US76_EARTH_RADIUS_M * zM) / denom;
}

/** Evaluate homosphere layers (z <= 86,000 m) directly via exact barometric equations. */
function evaluateHomosphere(zM: number): { pressurePa: number; temperatureK: number } {
  const hGeo = geometricToGeopotentialM(zM);

  let layer = US76_LAYERS[0];
  for (let i = US76_LAYERS.length - 1; i >= 0; i--) {
    if (hGeo >= US76_LAYERS[i].hBaseM) {
      layer = US76_LAYERS[i];
      break;
    }
  }

  const dh = hGeo - layer.hBaseM;
  if (Math.abs(layer.lapseKPerM) < 1e-12) {
    const t = layer.tBaseK;
    const p = layer.pBasePa * Math.exp((-STANDARD_G0 * dh) / (AIR_GAS_CONSTANT_J_PER_KG_K * t));
    return { pressurePa: p, temperatureK: t };
  }

  const t = Math.max(120, layer.tBaseK + layer.lapseKPerM * dh);
  const exp = -STANDARD_G0 / (AIR_GAS_CONSTANT_J_PER_KG_K * layer.lapseKPerM);
  const p = layer.pBasePa * Math.pow(t / layer.tBaseK, exp);
  return { pressurePa: p, temperatureK: t };
}

/** Cached exact mesopause state at `z = 86,000 m` for seamless thermosphere stitching. */
const MESOPAUSE_STATE = evaluateHomosphere(US76_MESOPAUSE_GEOMETRIC_M);

/** Piecewise thermosphere exponential bands above 86 km matching US-76 / CIRA-72 profile. */
interface ThermosphereBand {
  readonly zBaseM: number;
  readonly scaleHeightM: number;
  readonly pBasePa: number;
  readonly tBaseK: number;
  readonly tTopK: number;
  readonly zTopM: number;
}

function buildThermosphereBands(): readonly ThermosphereBand[] {
  const defs: readonly { zBaseM: number; zTopM: number; scaleHeightM: number; tTopK: number }[] = [
    { zBaseM: 86_000, zTopM: 100_000, scaleHeightM: 5_650, tTopK: 195.08 },
    { zBaseM: 100_000, zTopM: 120_000, scaleHeightM: 6_800, tTopK: 360.0 },
    { zBaseM: 120_000, zTopM: 150_000, scaleHeightM: 14_500, tTopK: 634.0 },
    { zBaseM: 150_000, zTopM: 200_000, scaleHeightM: 28_000, tTopK: 855.0 },
  ];

  const bands: ThermosphereBand[] = [];
  let p = MESOPAUSE_STATE.pressurePa;
  let t = MESOPAUSE_STATE.temperatureK;

  for (const def of defs) {
    bands.push({
      zBaseM: def.zBaseM,
      zTopM: def.zTopM,
      scaleHeightM: def.scaleHeightM,
      pBasePa: p,
      tBaseK: t,
      tTopK: def.tTopK,
    });
    p = p * Math.exp(-(def.zTopM - def.zBaseM) / def.scaleHeightM);
    t = def.tTopK;
  }
  return bands;
}

const THERMOSPHERE_BANDS: readonly ThermosphereBand[] = buildThermosphereBands();

/**
 * Evaluate the US Standard Atmosphere 1976 across all 7 homosphere layers (0 to 86 km)
 * plus a continuous exponential thermosphere tail tapering smoothly to exact vacuum at 200 km.
 */
export function evaluateUs76Atmosphere(altitudeM: number): AtmosphereSample {
  const z = Number.isFinite(altitudeM) ? altitudeM : 0;

  if (z <= US76_MESOPAUSE_GEOMETRIC_M) {
    const { pressurePa, temperatureK } = evaluateHomosphere(z);
    const densityKgM3 = pressurePa / (AIR_GAS_CONSTANT_J_PER_KG_K * temperatureK);
    const speedOfSoundMps = Math.sqrt(AIR_GAMMA * AIR_GAS_CONSTANT_J_PER_KG_K * temperatureK);
    return {
      altitudeM: z,
      densityKgM3,
      pressurePa,
      temperatureK,
      speedOfSoundMps,
    };
  }

  if (z >= ATMOSPHERE_VACUUM_CUTOFF_M) {
    const exosphereTempK = 855.0;
    return {
      altitudeM: z,
      densityKgM3: 0,
      pressurePa: 0,
      temperatureK: exosphereTempK,
      speedOfSoundMps: Math.sqrt(AIR_GAMMA * AIR_GAS_CONSTANT_J_PER_KG_K * exosphereTempK),
    };
  }

  let band = THERMOSPHERE_BANDS[THERMOSPHERE_BANDS.length - 1];
  for (let i = 0; i < THERMOSPHERE_BANDS.length; i++) {
    if (z <= THERMOSPHERE_BANDS[i].zTopM) {
      band = THERMOSPHERE_BANDS[i];
      break;
    }
  }

  const dz = z - band.zBaseM;
  const frac = clamp(dz / (band.zTopM - band.zBaseM), 0, 1);
  const temperatureK = lerp(band.tBaseK, band.tTopK, frac);
  let pressurePa = band.pBasePa * Math.exp(-dz / band.scaleHeightM);

  // Smooth C1 cosine taper over 185..200 km so pressure & density vanish cleanly at 200 km
  if (z > 185_000) {
    const taper = 0.5 * (1 + Math.cos(Math.PI * ((z - 185_000) / 15_000)));
    pressurePa *= taper;
  }

  const densityKgM3 = pressurePa / (AIR_GAS_CONSTANT_J_PER_KG_K * temperatureK);
  const speedOfSoundMps = Math.sqrt(AIR_GAMMA * AIR_GAS_CONSTANT_J_PER_KG_K * temperatureK);

  return {
    altitudeM: z,
    densityKgM3,
    pressurePa,
    temperatureK,
    speedOfSoundMps,
  };
}

// ---------------------------------------------------------------------------
// Cape Canaveral Upper-Altitude Jet-Stream Wind Profile
// ---------------------------------------------------------------------------

/** Smoothstep cubic interpolation in `[0, 1]`. */
function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

/**
 * Cape Canaveral LC-39A summer launch wind profile in local ENU coordinates (m / s):
 * - Calm near the pad (`~3 m/s` East).
 * - Peaks around `11–13 km` altitude (`~28 m/s` East-Northeast subtropical jet stream).
 * - Smoothly decays to exact `[0, 0, 0]` above `30 km`.
 */
export function evaluateLaunchWindEnuMps(altitudeM: number): Vec3 {
  if (!Number.isFinite(altitudeM) || altitudeM >= 30_000) return ZERO_VEC3;
  const h = Math.max(0, altitudeM);

  // Smooth upper cutoff envelope over 22..30 km
  const upperCutoff =
    h <= 22_000 ? 1 : 0.5 * (1 + Math.cos(Math.PI * clamp((h - 22_000) / 8_000, 0, 1)));

  // Low-altitude surface breeze near pad (~3.0 m/s East, fading above 6 km)
  const surfaceDecay = Math.exp(-h / 4_500);
  const baseEast = 3.0 * surfaceDecay;
  const baseNorth = 0.4 * surfaceDecay;

  // Subtropical jet stream peaking at 12 km (~28 m/s East-Northeast at ~70 deg azimuth)
  const jetRamp = smoothstep(500, 4_000, h);
  const dJet = (h - 12_000) / 4_200;
  const jetEnv = jetRamp * Math.exp(-0.5 * dJet * dJet);

  const windEast = (baseEast + 26.2 * jetEnv) * upperCutoff;
  const windNorth = (baseNorth + 9.5 * jetEnv) * upperCutoff;

  return [windEast, windNorth, 0];
}

// ---------------------------------------------------------------------------
// Saturn V Transonic Aerodynamics & Instrumentation Asymmetry
// ---------------------------------------------------------------------------

/** Saturn V core reference diameter `D_ref` (m, S-IC / S-II 10.06 m core). */
export const SATURN_V_REF_DIAMETER_M = SATURN_V_GEOMETRY.s1c.radiusM * 2;

/** Saturn V aerodynamic reference cross-sectional area `A_ref = pi * R^2` (m^2). */
export const SATURN_V_REF_AREA_M2 =
  Math.PI * SATURN_V_GEOMETRY.s1c.radiusM * SATURN_V_GEOMETRY.s1c.radiusM;

/** Piecewise smooth cosine-interpolated lookup table helper. */
function sampleSmoothTable(x: number, points: readonly (readonly [number, number])[]): number {
  if (x <= points[0][0]) return points[0][1];
  const last = points.length - 1;
  if (x >= points[last][0]) return points[last][1];

  for (let i = 0; i < last; i++) {
    const [x0, y0] = points[i];
    const [x1, y1] = points[i + 1];
    if (x >= x0 && x <= x1) {
      const t = (x - x0) / (x1 - x0);
      const mu = 0.5 * (1 - Math.cos(Math.PI * t));
      return lerp(y0, y1, mu);
    }
  }
  return points[last][1];
}

/**
 * NASA MSFC SA-506 Saturn V axial drag coefficient `C_D(Mach)` referenced to `A_ref`:
 * - Subsonic: `~0.28`
 * - Transonic drag rise peak: `~0.58` near Mach `1.10`
 * - Supersonic / hypersonic decay: `~0.22`
 */
const SATURN_V_CD_TABLE: readonly (readonly [number, number])[] = [
  [0.0, 0.28],
  [0.6, 0.28],
  [0.85, 0.35],
  [1.0, 0.52],
  [1.1, 0.58],
  [1.25, 0.55],
  [1.5, 0.45],
  [2.0, 0.34],
  [3.0, 0.26],
  [5.0, 0.22],
  [8.0, 0.21],
];

/** Evaluate Saturn V axial drag coefficient `C_D(mach, activeStage)` referenced to `A_ref`. */
export function evaluateSaturnVCd(mach: number, activeStage: SaturnVStageIndex): number {
  const m = Number.isFinite(mach) ? Math.max(0, mach) : 0;
  const baseCd = sampleSmoothTable(m, SATURN_V_CD_TABLE);
  if (activeStage === 1) return baseCd;
  if (activeStage === 2) return baseCd * 0.88;
  return baseCd * 0.52;
}

/**
 * Saturn V normal-force slope `C_N_alpha(Mach)` (per radian, referenced to `A_ref`):
 * includes slender-body lift plus S-IC tail fins & engine-shroud normal force.
 */
const SATURN_V_CN_ALPHA_TABLE: readonly (readonly [number, number])[] = [
  [0.0, 2.6],
  [0.6, 2.7],
  [0.95, 3.4],
  [1.1, 3.85],
  [1.4, 3.55],
  [2.0, 3.05],
  [3.5, 2.6],
  [6.0, 2.35],
];

/** Evaluate Saturn V aerodynamic normal-force slope `C_N_alpha` (per radian). */
export function evaluateSaturnVCnAlpha(mach: number, activeStage: SaturnVStageIndex): number {
  const m = Number.isFinite(mach) ? Math.max(0, mach) : 0;
  const base = sampleSmoothTable(m, SATURN_V_CN_ALPHA_TABLE);
  if (activeStage === 1) return base;
  if (activeStage === 2) return base * 0.72;
  return base * 0.42;
}

/**
 * Aerodynamic center-of-pressure Z coordinate in Saturn V body frame (m above S-IC gimbal plane).
 * Shifts forward slightly through transonic Mach 1.0–1.2 (authentic Saturn V marginal stability
 * requiring active F-1 TVC gimbals through Max-Q) and aft at higher supersonic Mach.
 */
const SATURN_V_CP_Z_STAGE1_TABLE: readonly (readonly [number, number])[] = [
  [0.0, 41.0],
  [0.7, 42.5],
  [1.05, 47.0],
  [1.3, 45.5],
  [2.0, 41.5],
  [4.0, 38.5],
];

/** Evaluate aerodynamic center-of-pressure Z position in Saturn V body frame (m). */
export function evaluateSaturnVCpBodyZM(mach: number, activeStage: SaturnVStageIndex): number {
  const m = Number.isFinite(mach) ? Math.max(0, mach) : 0;
  if (activeStage === 1) {
    return sampleSmoothTable(m, SATURN_V_CP_Z_STAGE1_TABLE);
  }
  if (activeStage === 2) {
    return 69.0;
  }
  return 83.0;
}

/**
 * Evaluate explicit instrumentation aerodynamic asymmetry disturbance torque in Saturn V
 * body frame (N*m): models S-IC LOX/cable tunnels, engine-shroud/fin fairing asymmetries,
 * IU telemetry raceways, and transonic shock-wave asymmetry.
 *
 * Scales directly with `q * A_ref * L_ref` (`L_ref = D_ref = 10.06 m`) so the flight computer's
 * TVC gimbals visibly trim it out (~0.15..0.35 deg) through Max-Q while vanishing in vacuum.
 */
export function evaluateAeroAsymmetryTorqueBodyNm(
  dynamicPressurePa: number,
  mach: number,
  activeStage: SaturnVStageIndex
): Vec3 {
  if (!Number.isFinite(dynamicPressurePa) || dynamicPressurePa <= 1e-6) return ZERO_VEC3;

  const m = Number.isFinite(mach) ? Math.max(0, mach) : 0;
  // Transonic shock-asymmetry amplification peaking near Mach 1.08
  const dm = (m - 1.08) / 0.38;
  const transonicFactor = 1.0 + 0.65 * Math.exp(-0.5 * dm * dm);

  const stageScale = activeStage === 1 ? 1.0 : activeStage === 2 ? 0.55 : 0.25;
  const qAl = dynamicPressurePa * SATURN_V_REF_AREA_M2 * SATURN_V_REF_DIAMETER_M * stageScale;

  // Dimensionless instrumentation asymmetry moment coefficients [Cm_yaw(X), Cm_pitch(Y), Cm_roll(Z)]
  // Pitch (+Y) tunnel/fairing asymmetry ~0.095, Yaw (+X) ~-0.042, Roll (+Z) fin/raceway cant ~0.016
  const cmYawX = -0.042 * transonicFactor;
  const cmPitchY = 0.095 * transonicFactor;
  const cmRollZ = 0.016 * transonicFactor;

  return [qAl * cmYawX, qAl * cmPitchY, qAl * cmRollZ];
}
