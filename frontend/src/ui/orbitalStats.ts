/**
 * Pure orbital mechanics, propulsion, and target-range telemetry computation
 * for Perilune's Kerbal-style Flight Stats HUD.
 *
 * Coordinate & Physical Conventions (strict SI units):
 * - Vehicle position `pos = [x, y, z]` is in Local Statio Tranquillitatis ENU (m),
 *   where Moon center is at `[0, 0, -MOON_RADIUS]`.
 * - Selenocentric radius vector: `r_moon = [x, y, z + MOON_RADIUS]` (m).
 * - Lunar North spin pole in ENU: `k_pole = [0, cos(lat), sin(lat)]`.
 * - Lunar angular velocity vector: `Omega = MOON_OMEGA * k_pole` (rad / s).
 * - Selenocentric inertial velocity: `v_inertial = v_enu + Omega × r_moon` (m / s).
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  CM_REENTRY_SPEC,
  CSM_SPEC,
  EARTH_BODY,
  LM_ASCENT_SPEC,
  MOON_BODY,
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  ZERO_VEC3,
  localEnuToBodyInertial,
  type AscentRendezvousTelemetry,
  type CislunarTelemetry,
  type GuidancePhase,
  type LaunchVehicleTelemetry,
  type ReentryTelemetry,
  type ReferenceFrameDescriptor,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";

/** High-level orbital trajectory regime for HUD display. */
export type OrbitRegime = "ORBITAL" | "SUBORBITAL" | "ESCAPE" | "SURFACE";

/** Unified propulsion, thrust-to-weight, and Tsiolkovsky ΔV summary for the active vehicle stage. */
export interface ActivePropulsionSummary {
  /** Active engine thrust magnitude (N). */
  thrustN: number;
  /** Effective specific impulse of the active propulsion stage (s). */
  ispSec: number;
  /** Remaining usable propellant in the active propulsion stage (kg). */
  propellantKg: number;
  /** Initial usable propellant of the active propulsion stage (kg). */
  propellantInitialKg: number;
  /** Remaining usable propellant percentage (`0..100`). */
  propellantPct: number;
  /** Remaining Tsiolkovsky delta-V `Isp * g0 * ln(m_total / m_burnout)` (m / s). */
  remainingDeltaVMps: number;
  /** Live Thrust-to-Weight Ratio `thrustN / (totalMassKg * g_local)`. */
  localTwr: number;
  /** Compact engine status badge (`"S-IC BURN"`, `"SECO-1"`, `"PAD IDLE"`, `"COAST"`, `"IGNITED"`, `"CUTOFF"`). */
  statusTag: string;
  /** Active engine cluster label (`"S-IC · 5×F-1"`, `"S-II · 4×J-2"`, `"SECO-1"`, `"TRW LMDE (DPS)"`). */
  engineLabel: string;
}

/** Computed flight, propulsion, target, and Keplerian orbital telemetry. */
export interface OrbitalFlightStats {
  /** Total surface-relative ENU speed `||v_enu||` (m / s). */
  surfaceSpeedMps: number;
  /** Total Moon-centered inertial speed `||v_enu + Omega × r||` (m / s). */
  inertialSpeedMps: number;
  /** Radial vertical speed (m / s; negative = descending). */
  verticalSpeedMps: number;
  /** Horizontal surface speed (m / s). */
  horizontalSpeedMps: number;
  /** Terrain altitude above local lunar surface (m). */
  altitudeM: number;
  /** Exact horizontal distance from vehicle to target site `hypot(dx, dy)` (m). */
  targetDistanceM: number;
  /** Compass bearing from vehicle to target site (deg clockwise from North, `[0, 360)`). */
  targetBearingDeg: number;
  /** 8-point cardinal direction from vehicle to target (`"N"`, `"NE"`, ..., `"W"`, `"NW"`). */
  targetCardinal: string;
  /** Unified active-stage propulsion, TWR, and Tsiolkovsky ΔV summary. */
  propulsion: ActivePropulsionSummary;
  /** Active thrust magnitude (N) — mirrors `propulsion.thrustN`. */
  thrustN: number;
  /** Active thrust magnitude (kN) — mirrors `propulsion.thrustN / 1000`. */
  thrustKn: number;
  /** Local gravitational acceleration `body.mu / r^2` (m / s^2). */
  localGravityMps2: number;
  /** Live local-body Thrust-to-Weight Ratio — mirrors `propulsion.localTwr`. */
  lunarTwr: number;
  /** Usable active-stage propellant remaining percentage (`0..100`) — mirrors `propulsion.propellantPct`. */
  dpsPropellantPct: number;
  /** Remaining Tsiolkovsky delta-V (m / s) — mirrors `propulsion.remainingDeltaVMps`. */
  remainingDeltaVMps: number;
  /** Classified orbital regime. */
  orbitRegime: OrbitRegime;
  /** Specific orbital mechanical energy `v^2 / 2 - mu / r` (m^2 / s^2). */
  specificEnergyM2PerS2: number;
  /** Semi-major axis `a = -mu / (2 * eps)` (m), or `null` if parabolic / surface. */
  semiMajorAxisM: number | null;
  /** Orbital eccentricity `e >= 0`, or `null` if surface. */
  eccentricity: number | null;
  /** Apoapsis altitude above `MOON_RADIUS`: `a * (1 + e) - R_moon` (m), or `null` if escape / surface. */
  apoapsisM: number | null;
  /** Periapsis altitude above `MOON_RADIUS`: `a * (1 - e) - R_moon` (m), or `null` if surface. */
  periapsisM: number | null;
  /** Orbital period `2 * pi * sqrt(a^3 / mu)` (s), or `null` if escape / surface. */
  periodSec: number | null;
  /** Orbital inclination relative to lunar spin pole (deg in `[0, 180]`), or `null` if surface / pure vertical. */
  inclinationDeg: number | null;
  /** True when inclination > 90 deg (retrograde / westward lunar orbit). */
  isRetrograde: boolean;
  /** True when vehicle is landed / resting on the lunar surface. */
  isSurface: boolean;
  /** True when airborne with periapsis below the mean lunar surface. */
  isSuborbital: boolean;
}

/** Fallback vacuum specific impulse for TRW LMDE when `ispSec` is uninitialized (s). */
const FALLBACK_DPS_ISP_SEC = 311;

/** Minimum specific angular momentum magnitude (m^2 / s) for a well-defined orbital plane. */
const MIN_ANGULAR_MOMENTUM_M2_S = 1e2;

const CARDINALS_8 = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"] as const;

function finiteOr(value: number, fallback = 0): number {
  return Number.isFinite(value) ? value : fallback;
}

function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}

/** Map compass bearing in `[0, 360)` degrees clockwise from North to an 8-point cardinal cue. */
export function bearingToCardinal(bearingDeg: number): string {
  const norm = ((finiteOr(bearingDeg, 0) % 360) + 360) % 360;
  const idx = Math.round(norm / 45) % 8;
  return CARDINALS_8[idx] ?? "N";
}

/**
 * Resolve unified propulsion, local TWR, and Tsiolkovsky ΔV telemetry for Saturn V launch,
 * Cislunar (S-IVB J-2 TLI / CSM AJ10-137 SPS), Lunar Ascent & Rendezvous (RS-18 APS / 16-jet LM RCS),
 * TEI / Reentry & Splashdown (AJ10-137 SPS / 12-jet CM-RCS), or LM-5 Eagle's Descent Propulsion System.
 */
export function resolveActivePropulsion(
  vehicle: VehicleState6Dof,
  launch: LaunchVehicleTelemetry | null | undefined,
  localGravityMps2: number,
  cislunar?: CislunarTelemetry | null,
  phase?: GuidancePhase,
  ascent?: AscentRendezvousTelemetry | null,
  reentry?: ReentryTelemetry | null
): ActivePropulsionSummary {
  const totalMassKg = Math.max(0, finiteOr(vehicle.mass.totalMassKg, 0));
  const safeG = Math.max(0, finiteOr(localGravityMps2, 0));

  if (reentry) {
    const dryMassKg = Math.max(
      0,
      finiteOr(vehicle.mass.dryMassKg, CM_REENTRY_SPEC.cmEntryDryMassKg)
    );
    if (!reentry.smJettisoned) {
      const ignited = Boolean(reentry.spsIgnited);
      const rawSpsThrust = finiteOr(reentry.spsThrustN, CSM_SPEC.spsThrustVacN);
      const thrustN = ignited ? Math.max(0, rawSpsThrust) : 0;
      const ispSec = CSM_SPEC.spsIspVacSec;
      const propellantKg = Math.max(0, finiteOr(reentry.spsPropellantKg, 0));
      const propellantInitialKg = CSM_SPEC.spsPropellantLoadedKg;
      const propellantPct =
        propellantInitialKg > 0 ? clamp((propellantKg / propellantInitialKg) * 100, 0, 100) : 0;
      const localTwr =
        ignited && totalMassKg > 0 && safeG > 0 ? thrustN / (totalMassKg * safeG) : 0;
      const burnoutMassKg = Math.max(dryMassKg, totalMassKg - propellantKg, 1);
      const remainingDeltaVMps =
        propellantKg > 0 && ispSec > 0 && totalMassKg > burnoutMassKg
          ? ispSec * STANDARD_G0 * Math.log(totalMassKg / burnoutMassKg)
          : 0;
      const statusTag = ignited
        ? phase === "MCC_RETURN_BURN"
          ? "MCC-5 BURN"
          : "TEI BURN"
        : "SPS STBY";

      return {
        thrustN,
        ispSec,
        propellantKg,
        propellantInitialKg,
        propellantPct,
        remainingDeltaVMps,
        localTwr,
        statusTag,
        engineLabel: "AJ10-137 SPS",
      };
    }

    // Post-SM jettison: 12-jet CM-RCS entry attitude & bank control
    let cmRcsThrustN = 0;
    for (const jet of vehicle.rcsJets) {
      if (jet.firing) {
        cmRcsThrustN += Math.max(0, finiteOr(jet.thrustN, CM_REENTRY_SPEC.cmRcsJetThrustN));
      }
    }
    const ispSec = CM_REENTRY_SPEC.cmRcsIspVacSec;
    const propellantKg = Math.max(0, finiteOr(reentry.cmRcsPropellantKg, 0));
    const propellantInitialKg = Math.max(
      0,
      finiteOr(reentry.cmRcsPropellantInitialKg, CM_REENTRY_SPEC.cmRcsPropellantKg)
    );
    const propellantPct =
      propellantInitialKg > 0 ? clamp((propellantKg / propellantInitialKg) * 100, 0, 100) : 0;
    const localTwr =
      cmRcsThrustN > 0 && totalMassKg > 0 && safeG > 0 ? cmRcsThrustN / (totalMassKg * safeG) : 0;
    const burnoutMassKg = Math.max(dryMassKg, totalMassKg - propellantKg, 1);
    const remainingDeltaVMps =
      propellantKg > 0 && ispSec > 0 && totalMassKg > burnoutMassKg
        ? ispSec * STANDARD_G0 * Math.log(totalMassKg / burnoutMassKg)
        : 0;
    const statusTag = reentry.splashedDown
      ? "SPLASHDOWN"
      : reentry.mainChutesDeployed
        ? "3× MAINS"
        : reentry.drogueDeployed
          ? "DROGUES"
          : cmRcsThrustN > 50
            ? "CM-RCS"
            : "BALLISTIC";

    return {
      thrustN: cmRcsThrustN,
      ispSec,
      propellantKg,
      propellantInitialKg,
      propellantPct,
      remainingDeltaVMps,
      localTwr,
      statusTag,
      engineLabel: "CM-RCS",
    };
  }

  if (ascent) {
    const isOrbitalRendezvousPhase =
      phase === "ASCENT_ORBIT" ||
      phase === "CSI_BURN" ||
      phase === "CDH_BURN" ||
      phase === "TPI_BURN" ||
      phase === "TPF_BRAKING" ||
      phase === "LUNAR_DOCKING" ||
      phase === "DOCKED_LUNAR_ORBIT";
    const useAps =
      ascent.apsIgnited ||
      ascent.activeManeuver === "P12_ASCENT" ||
      phase === "SURFACE_STAY" ||
      phase === "ASCENT_BURN" ||
      (!ascent.staged && !isOrbitalRendezvousPhase);

    const dryMassKg = Math.max(0, finiteOr(vehicle.mass.dryMassKg, LM_ASCENT_SPEC.dryMassKg));

    if (useAps) {
      const ignited = Boolean(ascent.apsIgnited);
      const rawApsThrust = finiteOr(ascent.apsThrustN, LM_ASCENT_SPEC.apsThrustVacN);
      const thrustN = ignited ? Math.max(0, rawApsThrust) : 0;
      const rawIsp = finiteOr(ascent.apsIspSec, LM_ASCENT_SPEC.apsIspVacSec);
      const ispSec = rawIsp > 0 ? rawIsp : LM_ASCENT_SPEC.apsIspVacSec;
      const propellantKg = Math.max(0, finiteOr(ascent.apsPropellantKg, 0));
      const propellantInitialKg = Math.max(
        0,
        finiteOr(ascent.apsPropellantInitialKg, LM_ASCENT_SPEC.apsPropellantLoadedKg)
      );
      const propellantPct =
        propellantInitialKg > 0
          ? clamp((propellantKg / propellantInitialKg) * 100, 0, 100)
          : clamp(finiteOr(ascent.apsPropellantPct, 0), 0, 100);
      const localTwr =
        ignited && totalMassKg > 0 && safeG > 0 ? thrustN / (totalMassKg * safeG) : 0;
      const rcsKg = Math.max(0, finiteOr(vehicle.propellant.rcsPropellantKg, 0));
      const postStagingBurnoutKg = Math.max(LM_ASCENT_SPEC.dryMassKg + rcsKg, 1);
      const effectiveWetMassKg = !ascent.staged ? postStagingBurnoutKg + propellantKg : totalMassKg;
      const burnoutMassKg = !ascent.staged
        ? postStagingBurnoutKg
        : Math.max(dryMassKg, totalMassKg - propellantKg, 1);
      const remainingDeltaVMps =
        propellantKg > 0 && ispSec > 0 && effectiveWetMassKg > burnoutMassKg
          ? ispSec * STANDARD_G0 * Math.log(effectiveWetMassKg / burnoutMassKg)
          : 0;
      const statusTag = ignited ? "APS BURN" : !ascent.staged ? "PAD STAY" : "APS CUTOFF";

      return {
        thrustN,
        ispSec,
        propellantKg,
        propellantInitialKg,
        propellantPct,
        remainingDeltaVMps,
        localTwr,
        statusTag,
        engineLabel: "RS-18 APS",
      };
    }

    // Orbital rendezvous phases: LM 16-jet Marquardt R-4D RCS drives CSI/CDH/TPI/TPF/Docking
    let rcsThrustN = 0;
    for (const jet of vehicle.rcsJets) {
      if (jet.firing) {
        rcsThrustN += Math.max(0, finiteOr(jet.thrustN, LM_ASCENT_SPEC.rcsJetThrustN));
      }
    }
    const ispSec = LM_ASCENT_SPEC.rcsIspVacSec;
    const propellantKg = Math.max(0, finiteOr(vehicle.propellant.rcsPropellantKg, 0));
    const propellantInitialKg = Math.max(
      0,
      finiteOr(vehicle.propellant.rcsPropellantInitialKg, 287)
    );
    const propellantPct =
      propellantInitialKg > 0 ? clamp((propellantKg / propellantInitialKg) * 100, 0, 100) : 0;
    const localTwr =
      rcsThrustN > 0 && totalMassKg > 0 && safeG > 0 ? rcsThrustN / (totalMassKg * safeG) : 0;
    const burnoutMassKg = Math.max(dryMassKg, totalMassKg - propellantKg, 1);
    const remainingDeltaVMps =
      propellantKg > 0 && ispSec > 0 && totalMassKg > burnoutMassKg
        ? ispSec * STANDARD_G0 * Math.log(totalMassKg / burnoutMassKg)
        : 0;
    const statusTag = ascent.docked ? "HARD DOCK" : rcsThrustN > 50 ? "RCS BURN" : "COAST";

    return {
      thrustN: rcsThrustN,
      ispSec,
      propellantKg,
      propellantInitialKg,
      propellantPct,
      remainingDeltaVMps,
      localTwr,
      statusTag,
      engineLabel: "LM RCS",
    };
  }

  const doiDpsOverride =
    phase === "DOI_BURN" && Boolean(cislunar) && !cislunar?.engineIgnited && vehicle.dps.ignited;

  if (cislunar && !doiDpsOverride) {
    const isSivb = cislunar.stackConfig === "SIVB_STACK";
    const ignited = Boolean(cislunar.engineIgnited);
    const thrustN = ignited ? Math.max(0, finiteOr(cislunar.engineThrustN, 0)) : 0;
    const fallbackIspSec = isSivb ? SIVB_TLI_SPEC.ispVacSec : CSM_SPEC.spsIspVacSec;
    const rawIsp = finiteOr(cislunar.engineIspSec, 0);
    const ispSec = rawIsp > 0 ? rawIsp : fallbackIspSec;
    const propellantKg = Math.max(
      0,
      finiteOr(isSivb ? cislunar.s4bPropellantKg : cislunar.spsPropellantKg, 0)
    );
    const propellantInitialKg = Math.max(
      0,
      finiteOr(isSivb ? cislunar.s4bPropellantInitialKg : cislunar.spsPropellantInitialKg, 0)
    );
    const propellantPct =
      propellantInitialKg > 0 ? clamp((propellantKg / propellantInitialKg) * 100, 0, 100) : 0;
    const dryMassKg = Math.max(0, finiteOr(vehicle.mass.dryMassKg, 0));
    const localTwr = ignited && totalMassKg > 0 && safeG > 0 ? thrustN / (totalMassKg * safeG) : 0;
    const burnoutMassKg = Math.max(dryMassKg, totalMassKg - propellantKg, 1);
    const remainingDeltaVMps =
      propellantKg > 0 && ispSec > 0 && totalMassKg > burnoutMassKg
        ? ispSec * STANDARD_G0 * Math.log(totalMassKg / burnoutMassKg)
        : 0;
    const thrustActive = ignited && thrustN > 50;
    const statusTag = thrustActive
      ? cislunar.activeEngine === "J2_TLI"
        ? "TLI BURN"
        : "SPS BURN"
      : "COAST";
    const engineLabel = isSivb ? "S-IVB J-2" : "CSM SPS";

    return {
      thrustN,
      ispSec,
      propellantKg,
      propellantInitialKg,
      propellantPct,
      remainingDeltaVMps,
      localTwr,
      statusTag,
      engineLabel,
    };
  }

  if (launch) {
    const thrustN = Math.max(0, finiteOr(launch.engineThrustN, 0));
    const stageSpec =
      SATURN_V_STAGES[Math.min(2, Math.max(0, launch.activeStage - 1))] ?? SATURN_V_STAGES[2];
    const fallbackIspSec =
      launch.activeStage === 1 && !launch.holdDownReleased
        ? stageSpec.ispSeaLevelSec
        : stageSpec.ispVacSec;
    const rawIsp = finiteOr(launch.engineIspSec, 0);
    const ispSec = rawIsp > 0 ? rawIsp : fallbackIspSec;
    const propellantKg = Math.max(0, finiteOr(launch.stagePropellantKg, 0));
    const propellantInitialKg = Math.max(0, finiteOr(launch.stagePropellantInitialKg, 0));
    const propellantPct = clamp(finiteOr(launch.stagePropellantPct, 0), 0, 100);
    const dryMassKg = Math.max(0, finiteOr(vehicle.mass.dryMassKg, 0));
    const localTwr = totalMassKg > 0 && safeG > 0 ? thrustN / (totalMassKg * safeG) : 0;
    const burnoutMassKg = Math.max(dryMassKg, totalMassKg - propellantKg, 1);
    const remainingDeltaVMps =
      propellantKg > 0 && ispSec > 0 && totalMassKg > burnoutMassKg
        ? ispSec * STANDARD_G0 * Math.log(totalMassKg / burnoutMassKg)
        : 0;
    const thrustActive = thrustN > 500;
    const statusTag = thrustActive
      ? `${launch.stageName} BURN`
      : launch.activeStage === 4
        ? "SECO-1"
        : launch.activeStage === 1 && !launch.holdDownReleased
          ? "PAD IDLE"
          : "COAST";
    const engineLabel =
      launch.activeStage === 1
        ? `S-IC · ${launch.enginesActive}×F-1`
        : launch.activeStage === 2
          ? `S-II · ${launch.enginesActive}×J-2`
          : launch.activeStage === 3
            ? `S-IVB · ${launch.enginesActive}×J-2`
            : "SECO-1";

    return {
      thrustN,
      ispSec,
      propellantKg,
      propellantInitialKg,
      propellantPct,
      remainingDeltaVMps,
      localTwr,
      statusTag,
      engineLabel,
    };
  }

  const thrustN = Math.max(0, finiteOr(vehicle.dps.thrustN, 0));
  const rawIsp = finiteOr(vehicle.dps.ispSec, FALLBACK_DPS_ISP_SEC);
  const ispSec = rawIsp > 0 ? rawIsp : FALLBACK_DPS_ISP_SEC;
  const propellantKg = Math.max(0, finiteOr(vehicle.propellant.dpsPropellantTotalKg, 0));
  const propellantInitialKg = Math.max(0, finiteOr(vehicle.propellant.dpsPropellantInitialKg, 0));
  const propellantPct = clamp(finiteOr(vehicle.propellant.dpsPropellantPct, 0), 0, 100);
  const dryMassKg = Math.max(0, finiteOr(vehicle.mass.dryMassKg, 0));
  const localTwr = totalMassKg > 0 && safeG > 0 ? thrustN / (totalMassKg * safeG) : 0;
  // Using burnoutMass = max(dryMass, totalMass - usableDpsProp) equals dryMass when RCS mass is
  // excluded, and cleanly reaches 0 m/s when DPS propellant is exhausted.
  const burnoutMassKg = Math.max(dryMassKg, totalMassKg - propellantKg);
  const remainingDeltaVMps =
    propellantKg > 0 && totalMassKg > burnoutMassKg && burnoutMassKg > 0
      ? ispSec * STANDARD_G0 * Math.log(totalMassKg / burnoutMassKg)
      : 0;
  const statusTag = vehicle.dps.ignited && thrustN > 50 ? "IGNITED" : "CUTOFF";

  return {
    thrustN,
    ispSec,
    propellantKg,
    propellantInitialKg,
    propellantPct,
    remainingDeltaVMps,
    localTwr,
    statusTag,
    engineLabel: "TRW LMDE (DPS)",
  };
}

/**
 * Compute Kerbal-style flight, propulsion, target, and Keplerian orbital telemetry
 * around the active celestial body (`cislunar.dominantBody` when cislunar telemetry
 * is present, otherwise `frame.bodyId`, defaulting to Moon / Tranquility Base ENU).
 */
export function computeOrbitalFlightStats(
  vehicle: VehicleState6Dof,
  targetSiteEnuM: Vec3 = ZERO_VEC3,
  frame: ReferenceFrameDescriptor = MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  launch: LaunchVehicleTelemetry | null = null,
  cislunar: CislunarTelemetry | null = null,
  phase?: GuidancePhase,
  ascent: AscentRendezvousTelemetry | null = null,
  reentry: ReentryTelemetry | null = null
): OrbitalFlightStats {
  const px = finiteOr(vehicle.positionEnuM[0], 0);
  const py = finiteOr(vehicle.positionEnuM[1], 0);
  const pz = finiteOr(vehicle.positionEnuM[2], 0);

  const vx = finiteOr(vehicle.velocityEnuMps[0], 0);
  const vy = finiteOr(vehicle.velocityEnuMps[1], 0);
  const vz = finiteOr(vehicle.velocityEnuMps[2], 0);

  // Target horizontal range and bearing from vehicle -> landing site in ENU plane
  const siteX = finiteOr(targetSiteEnuM[0], 0);
  const siteY = finiteOr(targetSiteEnuM[1], 0);
  const toTargetEast = siteX - px;
  const toTargetNorth = siteY - py;
  const isRecoveryEnu = frame.id === "EARTH_RECOVERY_ENU";
  const targetDistanceM = reentry
    ? isRecoveryEnu || reentry.smJettisoned
      ? Math.max(0, finiteOr(reentry.rangeToHornetM, 0))
      : Math.max(0, finiteOr(reentry.earthDistanceM, 0))
    : cislunar
      ? Math.max(0, finiteOr(cislunar.moonDistanceM, 0))
      : ascent
        ? Math.max(0, finiteOr(ascent.csmRangeM, 0))
        : Math.hypot(toTargetEast, toTargetNorth);
  const targetBearingDeg =
    !cislunar && !ascent && !reentry && targetDistanceM > 1e-3
      ? (((Math.atan2(toTargetEast, toTargetNorth) * RAD_TO_DEG) % 360) + 360) % 360
      : 0;
  const targetCardinal = bearingToCardinal(targetBearingDeg);

  // Body-centered inertial position/velocity & spin pole from active SOI or reference frame
  const inertialFrame = cislunar
    ? cislunar.dominantBody === "MOON"
      ? {
          rInertialM: [
            px - finiteOr(cislunar.moonPositionEciM[0], 0),
            py - finiteOr(cislunar.moonPositionEciM[1], 0),
            pz - finiteOr(cislunar.moonPositionEciM[2], 0),
          ] as Vec3,
          vInertialMps: [
            vx - finiteOr(cislunar.moonVelocityEciMps[0], 0),
            vy - finiteOr(cislunar.moonVelocityEciMps[1], 0),
            vz - finiteOr(cislunar.moonVelocityEciMps[2], 0),
          ] as Vec3,
          spinPoleUnit: [0, 0, 1] as Vec3,
          body: MOON_BODY,
        }
      : {
          rInertialM: [px, py, pz] as Vec3,
          vInertialMps: [vx, vy, vz] as Vec3,
          spinPoleUnit: [0, 0, 1] as Vec3,
          body: EARTH_BODY,
        }
    : localEnuToBodyInertial([px, py, pz], [vx, vy, vz], frame);

  const [rx, ry, rz] = inertialFrame.rInertialM;
  const [vix, viy, viz] = inertialFrame.vInertialMps;
  const [poleX, poleY, poleZ] = inertialFrame.spinPoleUnit;
  const bodyMu = inertialFrame.body.muM3PerS2;
  const bodyRadius = inertialFrame.body.radiusM;

  const rSq = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(rSq);

  const vInertialSq = vix * vix + viy * viy + viz * viz;
  const inertialSpeedMps = Math.sqrt(vInertialSq);

  const radialSpeedMps = r > 1 ? (rx * vix + ry * viy + rz * viz) / r : 0;
  const tangentialSpeedMps = Math.sqrt(Math.max(0, vInertialSq - radialSpeedMps * radialSpeedMps));

  const isBodyInertial = !cislunar && frame.kind === "BODY_INERTIAL";
  const surfaceSpeedMps = cislunar
    ? cislunar.dominantBody === "MOON"
      ? finiteOr(cislunar.moonRelativeSpeedMps, inertialSpeedMps)
      : finiteOr(cislunar.earthSpeedMps, inertialSpeedMps)
    : reentry
      ? isRecoveryEnu
        ? Math.hypot(vx, vy, vz)
        : finiteOr(reentry.earthSpeedMps, inertialSpeedMps)
      : isBodyInertial
        ? inertialSpeedMps
        : Math.hypot(vx, vy, vz);
  const verticalSpeedMps =
    cislunar || isBodyInertial ? radialSpeedMps : finiteOr(vehicle.verticalSpeedMps, vz);
  const horizontalSpeedMps =
    cislunar || isBodyInertial
      ? tangentialSpeedMps
      : Math.max(0, finiteOr(vehicle.horizontalSpeedMps, Math.hypot(vx, vy)));
  const altitudeM = cislunar
    ? cislunar.dominantBody === "MOON"
      ? finiteOr(cislunar.moonAltitudeM, r - bodyRadius)
      : finiteOr(cislunar.earthAltitudeM, r - bodyRadius)
    : reentry
      ? isRecoveryEnu
        ? finiteOr(vehicle.altitudeM, finiteOr(reentry.earthAltitudeM, 0))
        : finiteOr(reentry.earthAltitudeM, finiteOr(r - bodyRadius, 0))
      : isBodyInertial
        ? finiteOr(vehicle.altitudeM, r - bodyRadius)
        : finiteOr(vehicle.altitudeM, 0);

  // Local gravitational acceleration g_local = mu / r^2 (m / s^2)
  const localGravityMps2 = rSq > 1 ? bodyMu / rSq : inertialFrame.body.surfaceGravityMps2;

  // Unified active-stage propulsion, TWR, and Tsiolkovsky delta-V summary
  const propulsion = resolveActivePropulsion(
    vehicle,
    cislunar || ascent || reentry ? null : launch,
    localGravityMps2,
    cislunar,
    phase,
    ascent,
    reentry
  );
  const thrustN = propulsion.thrustN;
  const thrustKn = thrustN / 1000;
  const lunarTwr = propulsion.localTwr;
  const dpsPropellantPct = propulsion.propellantPct;
  const remainingDeltaVMps = propulsion.remainingDeltaVMps;

  // Specific orbital mechanical energy eps = v^2 / 2 - mu / r (m^2 / s^2)
  const specificEnergyM2PerS2 = r > 1 ? 0.5 * vInertialSq - bodyMu / r : 0;

  const isSurface = cislunar
    ? false
    : reentry
      ? Boolean(reentry.splashedDown) || phase === "SPLASHDOWN"
      : ascent
        ? (!ascent.staged && !ascent.apsIgnited && phase === "SURFACE_STAY") ||
          (!ascent.staged && !ascent.apsIgnited && altitudeM <= 0.5 && surfaceSpeedMps < 0.25)
        : vehicle.touchdownStatus === "LANDED_NOMINAL" ||
          vehicle.touchdownStatus === "LANDED_HARD" ||
          vehicle.touchdownStatus === "CRASHED" ||
          (altitudeM <= 0.5 && surfaceSpeedMps < 0.25);

  if (isSurface || r <= 1) {
    return {
      surfaceSpeedMps,
      inertialSpeedMps,
      verticalSpeedMps,
      horizontalSpeedMps,
      altitudeM,
      targetDistanceM,
      targetBearingDeg,
      targetCardinal,
      propulsion,
      thrustN,
      thrustKn,
      localGravityMps2,
      lunarTwr,
      dpsPropellantPct,
      remainingDeltaVMps,
      orbitRegime: "SURFACE",
      specificEnergyM2PerS2,
      semiMajorAxisM: null,
      eccentricity: null,
      apoapsisM: null,
      periapsisM: null,
      periodSec: null,
      inclinationDeg: null,
      isRetrograde: false,
      isSurface: true,
      isSuborbital: false,
    };
  }

  // Specific angular momentum h = r × v_inertial (m^2 / s)
  const hx = ry * viz - rz * viy;
  const hy = rz * vix - rx * viz;
  const hz = rx * viy - ry * vix;
  const hSq = hx * hx + hy * hy + hz * hz;
  const h = Math.sqrt(hSq);

  // Orbital inclination relative to body spin pole k_pole (deg in [0, 180])
  let inclinationDeg: number | null = null;
  let isRetrograde = false;
  if (h >= MIN_ANGULAR_MOMENTUM_M2_S) {
    const cosInc = clamp((hx * poleX + hy * poleY + hz * poleZ) / h, -1, 1);
    inclinationDeg = Math.acos(cosInc) * RAD_TO_DEG;
    isRetrograde = inclinationDeg > 90;
  }

  // Eccentricity e = sqrt(max(0, 1 + 2 * eps * h^2 / mu^2))
  const eccTerm = 1 + (2 * specificEnergyM2PerS2 * hSq) / (bodyMu * bodyMu);
  const eccentricity = Math.sqrt(Math.max(0, eccTerm));

  let semiMajorAxisM: number | null = null;
  let apoapsisM: number | null = null;
  let periapsisM: number | null = null;
  let periodSec: number | null = null;
  let orbitRegime: OrbitRegime;

  if (specificEnergyM2PerS2 < -1e-6) {
    // Bound elliptical / circular orbit
    const a = -bodyMu / (2 * specificEnergyM2PerS2);
    semiMajorAxisM = a;
    const rAp = a * (1 + eccentricity);
    const rPe = a * (1 - eccentricity);
    apoapsisM = rAp - bodyRadius;
    periapsisM = rPe - bodyRadius;
    periodSec = a > 0 ? 2 * Math.PI * Math.sqrt((a * a * a) / bodyMu) : null;
    orbitRegime = periapsisM < 0 ? "SUBORBITAL" : "ORBITAL";
  } else {
    // Parabolic or hyperbolic escape trajectory
    if (specificEnergyM2PerS2 > 1e-6) {
      semiMajorAxisM = -bodyMu / (2 * specificEnergyM2PerS2);
    }
    const semiLatusRectum = hSq / bodyMu;
    const rPe = semiLatusRectum / (1 + eccentricity);
    periapsisM = rPe - bodyRadius;
    apoapsisM = null;
    periodSec = null;
    orbitRegime = "ESCAPE";
  }

  return {
    surfaceSpeedMps,
    inertialSpeedMps,
    verticalSpeedMps,
    horizontalSpeedMps,
    altitudeM,
    targetDistanceM,
    targetBearingDeg,
    targetCardinal,
    propulsion,
    thrustN,
    thrustKn,
    localGravityMps2,
    lunarTwr,
    dpsPropellantPct,
    remainingDeltaVMps,
    orbitRegime,
    specificEnergyM2PerS2,
    semiMajorAxisM,
    eccentricity,
    apoapsisM,
    periapsisM,
    periodSec,
    inclinationDeg,
    isRetrograde,
    isSurface: false,
    isSuborbital: orbitRegime === "SUBORBITAL",
  };
}

/** Format an apsis altitude (m above mean lunar radius) cleanly for the Kerbal HUD bar. */
export function formatApsisLabel(
  meters: number | null,
  kind: "Ap" | "Pe",
  regime: OrbitRegime
): string {
  if (regime === "SURFACE") {
    return "SURFACE";
  }
  if (kind === "Ap" && regime === "ESCAPE") {
    return "ESC";
  }
  if (meters === null || !Number.isFinite(meters)) {
    return "---";
  }
  if (kind === "Pe" && meters < 0) {
    return "SUB";
  }
  const abs = Math.abs(meters);
  if (abs >= 10_000_000) {
    return `${(meters / 1_000_000).toFixed(1)} Mm`;
  }
  if (abs >= 100_000) {
    return `${(meters / 1000).toFixed(0)} km`;
  }
  if (abs >= 10_000) {
    return `${(meters / 1000).toFixed(1)} km`;
  }
  if (abs >= 1_000) {
    return `${(meters / 1000).toFixed(2)} km`;
  }
  return `${Math.round(meters)} m`;
}

/** Format compact HUD range/altitude distance (m / km / Mm) with high-contrast precision. */
export function formatHudDistance(meters: number): string {
  const m = finiteOr(meters, 0);
  const abs = Math.abs(m);
  if (abs >= 10_000_000) {
    return `${(m / 1_000_000).toFixed(1)} Mm`;
  }
  if (abs >= 100_000) {
    return `${(m / 1000).toFixed(1)} km`;
  }
  if (abs >= 10_000) {
    return `${(m / 1000).toFixed(2)} km`;
  }
  if (abs >= 1_000) {
    return `${(m / 1000).toFixed(2)} km`;
  }
  if (abs >= 100) {
    return `${m.toFixed(0)} m`;
  }
  return `${m.toFixed(1)} m`;
}

/** Format compact HUD speed value (m / s) with adaptive decimal precision. */
export function formatHudSpeed(mps: number, signed = false): string {
  const v = finiteOr(mps, 0);
  const abs = Math.abs(v);
  const decimals = abs >= 100 ? 1 : abs >= 10 ? 1 : 2;
  const formatted = Math.abs(v).toFixed(decimals);
  if (!signed) {
    return v < 0 ? `-${formatted}` : formatted;
  }
  return `${v >= 0 ? "+" : "-"}${formatted}`;
}
