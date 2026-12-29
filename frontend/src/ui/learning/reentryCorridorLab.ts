/**
 * Pure 2D spherical-Earth lifting atmospheric entry, Sutton-Graves thermal,
 * and corridor verdict physics engine for Perilune's Module 04 interactive
 * Reentry Corridor & Lifting Bank Lab.
 *
 * Grounded directly in `CM_REENTRY_SPEC`, `EARTH_RADIUS`, `EARTH_MU`, and
 * `STANDARD_G0` from `contracts/` with zero React or DOM dependencies.
 */

import {
  CM_REENTRY_SPEC,
  DEG_TO_RAD,
  EARTH_MU,
  EARTH_RADIUS,
  STANDARD_G0,
  type ObservatorySnapshot,
} from "../../contracts";
import { safeFinite } from "../format";

// ---------------------------------------------------------------------------
// Authentic Apollo 11 CM-107 Thermal & Corridor Constants
// ---------------------------------------------------------------------------

/** Sutton-Graves convective stagnation heating constant for Earth air (W * s^3 / (m^(5/2) * kg^(1/2))). */
const SUTTON_GRAVES_EARTH_K = 1.7415e-4;

/** Stefan-Boltzmann radiation constant (W / (m^2 * K^4)). */
const STEFAN_BOLTZMANN_SIGMA = 5.670374419e-8;

/** AVCOAT 5026-39 ablative heat-shield surface emissivity. */
const AVCOAT_EMISSIVITY = 0.85;

/** Thermal-inertia time constant for AVCOAT surface temperature response (s). */
const AVCOAT_THERMAL_TAU_SEC = 3.8;

/** Crew / structural peak deceleration limit defining the steep entry wall (G). */
export const STEEP_GLOAD_LIMIT_G = 12.0;

/** Apollo 11 Entry Interface altitude (km; 400,000 ft = 121.92 km). */
export const ENTRY_INTERFACE_ALT_KM = CM_REENTRY_SPEC.entryInterfaceAltM / 1000;

/** Default Apollo 11 nominal bank angle used to hit USS Hornet CV-12 (deg). */
export const APOLLO11_NOMINAL_BANK_DEG = 60;

/** Default Apollo 11 Entry Interface inertial speed (km / s). */
export const APOLLO11_NOMINAL_SPEED_KMS = 11.0;

/** Typical Low Earth Orbit capsule Entry Interface speed (km / s). */
export const LEO_ENTRY_SPEED_KMS = 7.8;

/** Slider bounds exported for UI & live-sync clamping. */
export const REENTRY_LAB_BOUNDS = {
  gammaMinDeg: -10.0,
  gammaMaxDeg: -4.0,
  gammaStepDeg: 0.02,
  bankMinDeg: 0,
  bankMaxDeg: 180,
  bankStepDeg: 1,
  speedMinKms: 7.8,
  speedMaxKms: 11.2,
  speedStepKms: 0.05,
} as const;

/** Corridor classification verdict for a simulated atmospheric entry. */
export type ReentryCorridorVerdict = "SKIP_OUT" | "NOMINAL_CAPTURE" | "STEEP_G_OVERLOAD";

/** User-adjustable inputs for the Reentry Corridor Lab. */
export interface ReentryCorridorInput {
  /** Entry Interface inertial flight-path angle (deg; negative descending, `-10.0` to `-4.0`). */
  readonly entryGammaDeg: number;
  /** Constant roll bank angle (`0°` = full lift-up, `90°` = lateral, `180°` = full lift-down). */
  readonly bankAngleDeg: number;
  /** Entry Interface inertial speed (km / s; `7.8` LEO to `11.2` lunar return). */
  readonly entrySpeedKms: number;
}

/** Single sampled trajectory point for the 2D SVG atmospheric corridor visualizer. */
export interface ReentryTrajectoryPoint {
  readonly rangeKm: number;
  readonly altitudeKm: number;
  readonly speedKms: number;
  readonly gLoad: number;
  readonly heatFluxWcm2: number;
  readonly inBlackout: boolean;
}

/** Complete physics output produced by `computeReentryCorridorLab`. */
export interface ReentryCorridorResult {
  readonly input: ReentryCorridorInput;
  readonly verdict: ReentryCorridorVerdict;
  readonly verdictLabel: string;
  /** Specific kinetic energy at Entry Interface `0.5 * v^2` (MJ / kg). */
  readonly specificKineticEnergyMjKg: number;
  /** Ratio of specific kinetic energy relative to a 7.8 km/s LEO reentry. */
  readonly leoEnergyMultiple: number;
  /** Peak sensed aerodynamic deceleration during entry (standard g's). */
  readonly peakGLoad: number;
  /** Peak stagnation convective + radiative heat flux (W / cm^2). */
  readonly peakHeatFluxWcm2: number;
  /** Peak AVCOAT 5026-39 surface temperature (K). */
  readonly peakAvcoatTempK: number;
  /** Cumulative duration spent above the 15 W/cm^2 S-band plasma blackout threshold (s). */
  readonly blackoutDurationSec: number;
  /** Total downrange ground track traveled from Entry Interface to splashdown / skip-out (km). */
  readonly downrangeKm: number;
  /** Nominal USS Hornet CV-12 downrange target from Entry Interface (km). */
  readonly hornetTargetRangeKm: number;
  /** Signed splashdown miss relative to USS Hornet CV-12 (`+` overshoot, `-` undershoot, km). */
  readonly hornetMissKm: number;
  /** Effective bank-modulated shallow skip-out angle limit at this speed & bank (deg). */
  readonly effectiveShallowLimitDeg: number;
  /** Effective bank-modulated steep 12 G angle limit at this speed & bank (deg). */
  readonly effectiveSteepLimitDeg: number;
  /** Minimum altitude reached along the atmospheric trajectory (km). */
  readonly minAltitudeKm: number;
  /** Sampled 2D trajectory points `(rangeKm, altitudeKm)` for smooth SVG rendering. */
  readonly trajectory: readonly ReentryTrajectoryPoint[];
  /** Concise plain-English physical diagnosis for learners. */
  readonly explanation: string;
}

/** Live-synced parameter set extracted from an `ObservatorySnapshot`. */
export interface LiveReentryLabParams {
  readonly entryGammaDeg: number;
  readonly bankAngleDeg: number;
  readonly entrySpeedKms: number;
  readonly sourceLabel: string;
}

// ---------------------------------------------------------------------------
// US Standard Atmosphere 1976 Piecewise-Exponential Density Table
// ---------------------------------------------------------------------------

/**
 * Smooth piecewise-exponential US-76 atmospheric density approximation (kg / m^3)
 * across `0..160 km` geometric altitude. Continuous at every node and matches
 * USSA76 within a few percent across the entire 30–122 km hypersonic corridor.
 */
const ATMO_NODES: readonly (readonly [number, number])[] = [
  [0, 1.225],
  [11_000, 3.6392e-1],
  [20_000, 8.8035e-2],
  [32_000, 1.3225e-2],
  [47_000, 1.4275e-3],
  [51_000, 8.616e-4],
  [61_000, 2.53e-4],
  [71_000, 6.421e-5],
  [86_000, 6.958e-6],
  [100_000, 5.604e-7],
  [110_000, 9.708e-8],
  [121_920, 1.78e-8],
  [140_000, 3.83e-9],
  [160_000, 1.23e-9],
];

function evaluateAirDensityKgM3(altitudeM: number): number {
  if (altitudeM <= 0) {
    return ATMO_NODES[0][1];
  }
  const last = ATMO_NODES[ATMO_NODES.length - 1];
  if (altitudeM >= last[0]) {
    const excessM = altitudeM - last[0];
    return last[1] * Math.exp(-excessM / 18_000);
  }
  for (let i = 0; i < ATMO_NODES.length - 1; i++) {
    const [h0, rho0] = ATMO_NODES[i];
    const [h1, rho1] = ATMO_NODES[i + 1];
    if (altitudeM <= h1) {
      const frac = (altitudeM - h0) / (h1 - h0);
      return rho0 * Math.pow(rho1 / rho0, frac);
    }
  }
  return 0;
}

/** Sutton-Graves convective + superorbital Tauber-Sutton radiative stagnation heat flux (W / cm^2). */
function evaluateStagnationHeatFluxWcm2(densityKgM3: number, speedMps: number): number {
  if (densityKgM3 <= 1e-12 || speedMps < 100) {
    return 0;
  }
  const rn = CM_REENTRY_SPEC.cmNoseRadiusM;
  const qConvWm2 =
    SUTTON_GRAVES_EARTH_K * Math.sqrt(densityKgM3 / rn) * speedMps * speedMps * speedMps;
  const convectiveWcm2 = qConvWm2 * 1e-4;

  let radiativeWcm2 = 0;
  const vKms = speedMps * 1e-3;
  if (vKms > 8.0) {
    const dvNorm = (vKms - 8.0) / 2.5;
    radiativeWcm2 = 2.5e6 * Math.sqrt(rn) * Math.pow(densityKgM3, 1.2) * Math.pow(dvNorm, 3.6);
  }

  return convectiveWcm2 + radiativeWcm2;
}

function clamp(value: number, min: number, max: number): number {
  const safe = safeFinite(value, min);
  if (safe < min) return min;
  if (safe > max) return max;
  return safe;
}

// ---------------------------------------------------------------------------
// 2D Spherical-Earth Lifting Entry RK4 Integrator
// ---------------------------------------------------------------------------

interface PlanarState {
  readonly r: number; // geocentric radius (m)
  readonly v: number; // speed (m / s)
  readonly gamma: number; // flight-path angle (rad)
  readonly theta: number; // downrange central angle (rad)
}

interface PlanarDeriv {
  readonly dr: number;
  readonly dv: number;
  readonly dgamma: number;
  readonly dtheta: number;
}

const CM_MASS_KG = CM_REENTRY_SPEC.cmEntryTotalMassKg;
const CM_CD_AREA = CM_REENTRY_SPEC.hypersonicCd * CM_REENTRY_SPEC.cmReferenceAreaM2;
const CM_CL_AREA = CM_REENTRY_SPEC.hypersonicCl * CM_REENTRY_SPEC.cmReferenceAreaM2;

function evaluatePlanarDerivatives(state: PlanarState, liftCos: number): PlanarDeriv {
  const altM = Math.max(0, state.r - EARTH_RADIUS);
  const rho = evaluateAirDensityKgM3(altM);
  const v = Math.max(10, state.v);
  const q = 0.5 * rho * v * v;

  // Keep hypersonic/subsonic capsule aerodynamics during atmospheric flight;
  // below main chute altitude (3 km), smoothly settle toward ~9 m/s terminal descent.
  const cdArea = CM_CD_AREA;
  const clArea = altM > CM_REENTRY_SPEC.drogueDeployAltM ? CM_CL_AREA : 0;

  const dragAccel = (q * cdArea) / CM_MASS_KG;
  const liftAccel = (q * clArea * liftCos) / CM_MASS_KG;
  const gravity = EARTH_MU / (state.r * state.r);

  const sinG = Math.sin(state.gamma);
  const cosG = Math.cos(state.gamma);

  return {
    dr: v * sinG,
    dv: -dragAccel - gravity * sinG,
    dgamma: liftAccel / v + (v / state.r - gravity / v) * cosG,
    dtheta: (v * cosG) / state.r,
  };
}

function rk4StepPlanar(state: PlanarState, dt: number, liftCos: number): PlanarState {
  const k1 = evaluatePlanarDerivatives(state, liftCos);
  const s2: PlanarState = {
    r: state.r + 0.5 * dt * k1.dr,
    v: Math.max(5, state.v + 0.5 * dt * k1.dv),
    gamma: state.gamma + 0.5 * dt * k1.dgamma,
    theta: state.theta + 0.5 * dt * k1.dtheta,
  };
  const k2 = evaluatePlanarDerivatives(s2, liftCos);
  const s3: PlanarState = {
    r: state.r + 0.5 * dt * k2.dr,
    v: Math.max(5, state.v + 0.5 * dt * k2.dv),
    gamma: state.gamma + 0.5 * dt * k2.dgamma,
    theta: state.theta + 0.5 * dt * k2.dtheta,
  };
  const k3 = evaluatePlanarDerivatives(s3, liftCos);
  const s4: PlanarState = {
    r: state.r + dt * k3.dr,
    v: Math.max(5, state.v + dt * k3.dv),
    gamma: state.gamma + dt * k3.dgamma,
    theta: state.theta + dt * k3.dtheta,
  };
  const k4 = evaluatePlanarDerivatives(s4, liftCos);

  return {
    r: state.r + (dt / 6) * (k1.dr + 2 * k2.dr + 2 * k3.dr + k4.dr),
    v: Math.max(5, state.v + (dt / 6) * (k1.dv + 2 * k2.dv + 2 * k3.dv + k4.dv)),
    gamma: state.gamma + (dt / 6) * (k1.dgamma + 2 * k2.dgamma + 2 * k3.dgamma + k4.dgamma),
    theta: state.theta + (dt / 6) * (k1.dtheta + 2 * k2.dtheta + 2 * k3.dtheta + k4.dtheta),
  };
}

interface RawTrajectoryRun {
  readonly skippedOut: boolean;
  readonly peakGLoad: number;
  readonly peakHeatFluxWcm2: number;
  readonly peakAvcoatTempK: number;
  readonly blackoutDurationSec: number;
  readonly downrangeKm: number;
  readonly minAltitudeKm: number;
  readonly trajectory: readonly ReentryTrajectoryPoint[];
}

function integratePlanarEntry(
  entryGammaDeg: number,
  bankAngleDeg: number,
  entrySpeedKms: number
): RawTrajectoryRun {
  const eiAltM = CM_REENTRY_SPEC.entryInterfaceAltM;
  const liftCos = Math.cos(bankAngleDeg * DEG_TO_RAD);

  let state: PlanarState = {
    r: EARTH_RADIUS + eiAltM,
    v: entrySpeedKms * 1000,
    gamma: entryGammaDeg * DEG_TO_RAD,
    theta: 0,
  };

  let peakGLoad = 0;
  let peakHeatFluxWcm2 = 0;
  let avcoatTempK = 300;
  let peakAvcoatTempK = 300;
  let blackoutDurationSec = 0;
  let minAltitudeKm = eiAltM / 1000;
  let skippedOut = false;
  let enteredDenseAir = false;

  const points: ReentryTrajectoryPoint[] = [
    {
      rangeKm: 0,
      altitudeKm: eiAltM / 1000,
      speedKms: entrySpeedKms,
      gLoad: 0,
      heatFluxWcm2: 0,
      inBlackout: false,
    },
  ];

  let elapsedSec = 0;
  let lastSampleSec = 0;
  const maxSteps = 8_000; // adaptive RK4: covers even long skip-lob glides all the way to splashdown

  for (let step = 1; step <= maxSteps; step++) {
    const curAltM = state.r - EARTH_RADIUS;
    const dt = curAltM < 85_000 ? 0.5 : 2.0;
    state = rk4StepPlanar(state, dt, liftCos);
    elapsedSec += dt;

    const altM = state.r - EARTH_RADIUS;
    const altKm = altM / 1000;
    const rangeKm = (EARTH_RADIUS * state.theta) / 1000;

    if (altKm < minAltitudeKm) {
      minAltitudeKm = Math.max(0, altKm);
    }
    if (altKm < 95) {
      enteredDenseAir = true;
    }

    const rho = evaluateAirDensityKgM3(Math.max(0, altM));
    const q = 0.5 * rho * state.v * state.v;
    const dragAccel = (q * CM_CD_AREA) / CM_MASS_KG;
    const liftAccel = (q * CM_CL_AREA) / CM_MASS_KG;
    const gLoad =
      altM > CM_REENTRY_SPEC.drogueDeployAltM
        ? Math.hypot(dragAccel, liftAccel) / STANDARD_G0
        : dragAccel / STANDARD_G0;

    const heatFluxWcm2 = evaluateStagnationHeatFluxWcm2(rho, state.v);
    const inBlackout = heatFluxWcm2 >= CM_REENTRY_SPEC.blackoutHeatFluxThresholdWcm2;

    if (gLoad > peakGLoad) peakGLoad = gLoad;
    if (heatFluxWcm2 > peakHeatFluxWcm2) peakHeatFluxWcm2 = heatFluxWcm2;
    if (inBlackout) blackoutDurationSec += dt;

    // First-order thermal-inertia AVCOAT char equilibrium temperature
    const qWm2 = heatFluxWcm2 * 1e4;
    const tEq = Math.max(
      300,
      Math.pow(qWm2 / (AVCOAT_EMISSIVITY * STEFAN_BOLTZMANN_SIGMA) + Math.pow(300, 4), 0.25)
    );
    avcoatTempK +=
      ((tEq - avcoatTempK) * Math.min(dt, AVCOAT_THERMAL_TAU_SEC)) / AVCOAT_THERMAL_TAU_SEC;
    if (avcoatTempK > peakAvcoatTempK) {
      peakAvcoatTempK = avcoatTempK;
    }

    // Record compact smooth trajectory sample roughly every 4 seconds (plus terminal events)
    const shouldSample = elapsedSec - lastSampleSec >= 4.0 || altM <= 0;

    // Detect atmospheric skip-out: bouncing back above Entry Interface (121.92 km) onto a high orbit
    if (enteredDenseAir && altM > eiAltM && state.gamma > 0) {
      const specificEnergy = 0.5 * state.v * state.v - EARTH_MU / state.r;
      const hAngMom = state.r * state.v * Math.cos(state.gamma);
      const eccSq = Math.max(
        0,
        1 + (2 * specificEnergy * hAngMom * hAngMom) / (EARTH_MU * EARTH_MU)
      );
      const ecc = Math.sqrt(eccSq);
      const apogeeAltKm =
        specificEnergy >= 0
          ? 50_000
          : ((-EARTH_MU / (2 * specificEnergy)) * (1 + ecc) - EARTH_RADIUS) / 1000;
      if (specificEnergy >= 0 || apogeeAltKm > 400 || state.v > 8_200) {
        skippedOut = true;
        points.push({
          rangeKm,
          altitudeKm: altKm,
          speedKms: state.v / 1000,
          gLoad,
          heatFluxWcm2,
          inBlackout,
        });
        break;
      }
    }

    // Earth Landing System parachute descent: below 24,000 ft (7.3 km) & subsonic, drogues + mains settle vertically
    if (altM <= CM_REENTRY_SPEC.drogueDeployAltM && state.v < 350) {
      points.push({
        rangeKm,
        altitudeKm: Math.max(0, altKm),
        speedKms: state.v / 1000,
        gLoad,
        heatFluxWcm2: 0,
        inBlackout: false,
      });
      points.push({
        rangeKm: rangeKm + 3,
        altitudeKm: 0,
        speedKms: 0.0085,
        gLoad: 1.0,
        heatFluxWcm2: 0,
        inBlackout: false,
      });
      minAltitudeKm = 0;
      break;
    }

    if (altM <= 0) {
      points.push({
        rangeKm,
        altitudeKm: 0,
        speedKms: state.v / 1000,
        gLoad,
        heatFluxWcm2: 0,
        inBlackout: false,
      });
      minAltitudeKm = 0;
      break;
    }

    if (shouldSample) {
      lastSampleSec = elapsedSec;
      points.push({
        rangeKm,
        altitudeKm: altKm,
        speedKms: state.v / 1000,
        gLoad,
        heatFluxWcm2,
        inBlackout,
      });
    }
  }

  // If the capsule never descended below 50 km across the full integration horizon, it skipped out into space
  if (!skippedOut && state.r - EARTH_RADIUS > 50_000) {
    skippedOut = true;
  }

  const finalPoint = points[points.length - 1];
  return {
    skippedOut,
    peakGLoad,
    peakHeatFluxWcm2,
    peakAvcoatTempK,
    blackoutDurationSec,
    downrangeKm: finalPoint.rangeKm,
    minAltitudeKm,
    trajectory: points,
  };
}

/**
 * Calibrated USS Hornet CV-12 target downrange from Entry Interface (km),
 * equal to the nominal Apollo 11 (`-6.48°`, `60°` bank, `11.0 km/s`) trajectory.
 */
export const USS_HORNET_TARGET_RANGE_KM: number = Math.round(
  integratePlanarEntry(
    CM_REENTRY_SPEC.targetEntryGammaDeg,
    APOLLO11_NOMINAL_BANK_DEG,
    APOLLO11_NOMINAL_SPEED_KMS
  ).downrangeKm
);

/**
 * Estimate bank- and speed-modulated effective corridor boundaries (`shallow` and `steep`, deg).
 * - `0°` lift-up widens steep margin slightly while raising skip-out sensitivity.
 * - `180°` lift-down lowers skip-out threshold (captures shallower entries) while tightening steep G margin.
 */
function computeEffectiveCorridorLimits(
  bankAngleDeg: number,
  entrySpeedKms: number
): { readonly shallowDeg: number; readonly steepDeg: number } {
  const liftCos = Math.cos(bankAngleDeg * DEG_TO_RAD); // +1 lift-up, -1 lift-down
  const speedRatio = clamp(
    (entrySpeedKms - LEO_ENTRY_SPEED_KMS) / (11.0 - LEO_ENTRY_SPEED_KMS),
    0,
    1.2
  );

  // At lunar return (11.0 km/s): shallow limit shifts from ~-5.7° (0° lift-up) to ~-4.9° (180° lift-down)
  const baseShallow = CM_REENTRY_SPEC.corridorShallowGammaDeg; // -5.3
  const shallowDeg = baseShallow - liftCos * 0.42 * speedRatio + (1 - speedRatio) * 1.4;

  // At lunar return (11.0 km/s): steep 12G limit shifts from ~-8.15° (0° lift-up) to ~-7.25° (180° lift-down)
  const baseSteep = CM_REENTRY_SPEC.corridorSteepGammaDeg; // -7.7
  const steepDeg = baseSteep - liftCos * 0.45 * speedRatio - (1 - speedRatio) * 2.1;

  return {
    shallowDeg: Number(shallowDeg.toFixed(2)),
    steepDeg: Number(steepDeg.toFixed(2)),
  };
}

/**
 * Run the pure 2D lifting atmospheric entry model and classify the corridor outcome.
 */
export function computeReentryCorridorLab(rawInput: ReentryCorridorInput): ReentryCorridorResult {
  const entryGammaDeg = clamp(
    rawInput.entryGammaDeg,
    REENTRY_LAB_BOUNDS.gammaMinDeg,
    REENTRY_LAB_BOUNDS.gammaMaxDeg
  );
  const bankAngleDeg = clamp(
    rawInput.bankAngleDeg,
    REENTRY_LAB_BOUNDS.bankMinDeg,
    REENTRY_LAB_BOUNDS.bankMaxDeg
  );
  const entrySpeedKms = clamp(
    rawInput.entrySpeedKms,
    REENTRY_LAB_BOUNDS.speedMinKms,
    REENTRY_LAB_BOUNDS.speedMaxKms
  );

  const input: ReentryCorridorInput = {
    entryGammaDeg,
    bankAngleDeg,
    entrySpeedKms,
  };

  const run = integratePlanarEntry(entryGammaDeg, bankAngleDeg, entrySpeedKms);
  const { shallowDeg, steepDeg } = computeEffectiveCorridorLimits(bankAngleDeg, entrySpeedKms);

  const specificKineticEnergyMjKg = (0.5 * (entrySpeedKms * 1000) ** 2) / 1_000_000;
  const leoSpecificEnergyMjKg = (0.5 * (LEO_ENTRY_SPEED_KMS * 1000) ** 2) / 1_000_000;
  const leoEnergyMultiple = specificKineticEnergyMjKg / leoSpecificEnergyMjKg;

  // Drive corridor verdict strictly from the integrated RK4 physics outcome
  let verdict: ReentryCorridorVerdict = "NOMINAL_CAPTURE";
  if (run.skippedOut) {
    verdict = "SKIP_OUT";
  } else if (run.peakGLoad > STEEP_GLOAD_LIMIT_G) {
    verdict = "STEEP_G_OVERLOAD";
  }

  const hornetTargetRangeKm = USS_HORNET_TARGET_RANGE_KM;
  const hornetMissKm = run.downrangeKm - hornetTargetRangeKm;

  let verdictLabel: string;
  let explanation: string;
  if (verdict === "SKIP_OUT") {
    verdictLabel = "SKIP-OUT TO SPACE";
    explanation = `At γ = ${entryGammaDeg.toFixed(2)}° and ${entrySpeedKms.toFixed(2)} km/s (bank ${Math.round(bankAngleDeg)}°), upper air density is too thin to capture CM-107. Centrifugal + upward lift skip the capsule back above 121.9 km after Service Module jettison — roll toward 180° lift-down or steepen γ below ${shallowDeg.toFixed(1)}°.`;
  } else if (verdict === "STEEP_G_OVERLOAD") {
    verdictLabel = "STEEP >12 G OVERLOAD";
    explanation = `Plunging at γ = ${entryGammaDeg.toFixed(2)}° slams CM-107 into dense lower air too fast, driving deceleration to ${run.peakGLoad.toFixed(1)} G (> 12 G limit) and ${Math.round(run.peakHeatFluxWcm2)} W/cm² peak flux. Shallow γ above ${steepDeg.toFixed(1)}° or roll toward 0° lift-up to arrest the dive.`;
  } else {
    verdictLabel = "NOMINAL CAPTURE";
    const missAbs = Math.round(Math.abs(hornetMissKm));
    const missDir =
      missAbs < 40
        ? "right on target at USS Hornet CV-12"
        : hornetMissKm > 0
          ? `${missAbs.toLocaleString("en-US")} km long of USS Hornet (roll toward 180° lift-down to shorten)`
          : `${missAbs.toLocaleString("en-US")} km short of USS Hornet (roll toward 0° lift-up to extend)`;
    explanation = `Clean atmospheric capture inside the 2.4° corridor: ${specificKineticEnergyMjKg.toFixed(1)} MJ/kg (${leoEnergyMultiple.toFixed(2)}× LEO) dissipates safely at ${run.peakGLoad.toFixed(1)} G peak and ${Math.round(run.peakAvcoatTempK)} K AVCOAT temp, landing ${missDir}.`;
  }

  return {
    input,
    verdict,
    verdictLabel,
    specificKineticEnergyMjKg,
    leoEnergyMultiple,
    peakGLoad: run.peakGLoad,
    peakHeatFluxWcm2: run.peakHeatFluxWcm2,
    peakAvcoatTempK: run.peakAvcoatTempK,
    blackoutDurationSec: run.blackoutDurationSec,
    downrangeKm: run.downrangeKm,
    hornetTargetRangeKm,
    hornetMissKm,
    effectiveShallowLimitDeg: shallowDeg,
    effectiveSteepLimitDeg: steepDeg,
    minAltitudeKm: run.minAltitudeKm,
    trajectory: run.trajectory,
    explanation,
  };
}

/**
 * Extract safe, slider-clamped reentry lab parameters from a live `ObservatorySnapshot`
 * for the "Sync from Live Sim" button.
 */
export function extractLiveReentryLabParams(
  snapshot: ObservatorySnapshot | null
): LiveReentryLabParams {
  const reentry = snapshot?.reentry;
  if (!snapshot || !reentry) {
    return {
      entryGammaDeg: CM_REENTRY_SPEC.targetEntryGammaDeg,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
      sourceLabel: "Apollo 11 Nominal EI Target (-6.48° · 11.0 km/s)",
    };
  }

  const rawGamma =
    reentry.predictedEntryGammaDeg !== null && Number.isFinite(reentry.predictedEntryGammaDeg)
      ? reentry.predictedEntryGammaDeg
      : Number.isFinite(reentry.flightPathAngleDeg) &&
          reentry.flightPathAngleDeg <= -2.0 &&
          reentry.flightPathAngleDeg >= -15.0
        ? reentry.flightPathAngleDeg
        : CM_REENTRY_SPEC.targetEntryGammaDeg;

  const rawBank = Number.isFinite(reentry.bankAngleDeg)
    ? Math.abs(reentry.bankAngleDeg)
    : APOLLO11_NOMINAL_BANK_DEG;

  const speedKms =
    Number.isFinite(reentry.earthSpeedMps) && reentry.earthSpeedMps > 5_000
      ? reentry.earthSpeedMps / 1000
      : APOLLO11_NOMINAL_SPEED_KMS;

  return {
    entryGammaDeg: clamp(rawGamma, REENTRY_LAB_BOUNDS.gammaMinDeg, REENTRY_LAB_BOUNDS.gammaMaxDeg),
    bankAngleDeg: clamp(rawBank, REENTRY_LAB_BOUNDS.bankMinDeg, REENTRY_LAB_BOUNDS.bankMaxDeg),
    entrySpeedKms: clamp(speedKms, REENTRY_LAB_BOUNDS.speedMinKms, REENTRY_LAB_BOUNDS.speedMaxKms),
    sourceLabel: `Live ${snapshot.phase} · γ ${rawGamma.toFixed(2)}° · Bank ${Math.round(rawBank)}°`,
  };
}
