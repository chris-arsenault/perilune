/**
 * Apollo 11 Stage 4 Lunar Orbital Rendezvous Targeting, Exact ENU -> MCI Frame Handoff,
 * Universal-Variable Lambert Solver & Full-Gravity Shooting Refinement.
 *
 * CORE INVARIANT:
 * Zero state resets or velocity teleports! Every targeting function returns an exact
 * `deltaVMciMps` vector, burn attitude, and estimated finite-burn duration for real thrust
 * integration using actual remaining LM-5 Eagle APS / RCS propellants.
 *
 * 100% pure float64 TypeScript with zero React or DOM dependencies.
 */

import {
  DEG_TO_RAD,
  FOOTPAD_Z_BODY_M,
  IDENTITY_QUAT,
  LM_ASCENT_SPEC,
  MOON_J2,
  MOON_MU,
  MOON_OMEGA,
  MOON_RADIUS,
  RAD_TO_DEG,
  STANDARD_G0,
  TRANQUILITY_TERRAIN_META,
  ZERO_VEC3,
  type AscentScenarioPreset,
  type FullVehiclePropellantTree,
  type Mat3,
  type Quat,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { buildCislunarAttitude } from "./cislunarPhysics";
import {
  EQUATORIAL_MOON_PLANE,
  getTranquilityBasisMci,
  tranquilityEnuToMoonInertial,
  type MoonOrbitPlane,
} from "./ephemeris";
import { rk4CombineVec3 } from "./integrator";
import { getSurfaceEnuZ } from "./terrain";
import {
  clamp,
  invertMat3,
  mat3MulVec,
  mat3Transpose,
  quatInvRotateVec,
  quatNormalize,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  wrapAngleRad,
} from "./vecMath";

// ---------------------------------------------------------------------------
// Constants & Numeric Guards
// ---------------------------------------------------------------------------

/** Maximum Apollo LM Rendezvous Radar transponder acquisition range (~400 nmi = 740 km, m). */
export const RENDEZVOUS_RADAR_MAX_RANGE_M = 740_000;

/** Default 4-jet LM RCS translational thrust magnitude for orbital rendezvous burns (4 x 445 N). */
export const LM_RCS_4JET_TRANSLATION_THRUST_N = 4 * LM_ASCENT_SPEC.rcsJetThrustN; // 1,780 N

/** Default Apollo 11 Terminal Phase Initiation (TPI) orbital transfer angle (130 deg, rad). */
export const APOLLO11_TPI_TRANSFER_ANGLE_RAD = 130 * DEG_TO_RAD;

/** Hard-dock capture envelope thresholds. */
export const LUNAR_DOCKING_MAX_RANGE_M = 1.0;
export const LUNAR_DOCKING_MAX_SPEED_MPS = 0.25;

function finiteOrZero(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

function finiteNonNeg(value: number): number {
  return Number.isFinite(value) && value > 0 ? value : 0;
}

function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]);
}

function sanitizeVec3(v: Vec3, fallback: Vec3 = ZERO_VEC3): Vec3 {
  return isFiniteVec3(v) ? v : fallback;
}

/** Estimate finite-burn duration via exact Tsiolkovsky rocket equation (s). */
export function estimateFiniteBurnDurationSec(
  deltaVMagMps: number,
  vehicleMassKg: number,
  thrustN: number = LM_RCS_4JET_TRANSLATION_THRUST_N,
  ispSec: number = LM_ASCENT_SPEC.rcsIspVacSec
): number {
  const dv = finiteNonNeg(deltaVMagMps);
  const m = Math.max(100, finiteNonNeg(vehicleMassKg));
  const f = Math.max(1, finiteNonNeg(thrustN));
  const ve = Math.max(100, finiteNonNeg(ispSec) * STANDARD_G0);
  if (dv <= 1e-6) return 0;
  return ((m * ve) / f) * (1 - Math.exp(-dv / ve));
}

// ---------------------------------------------------------------------------
// Public Interfaces
// ---------------------------------------------------------------------------

/** Osculating 2-body selenocentric orbital elements in `MOON_INERTIAL` (MCI). */
export interface LunarOrbitalElementsMci {
  readonly semiMajorAxisM: number;
  readonly eccentricity: number;
  readonly periluneAltM: number;
  readonly apoluneAltM: number;
  readonly periodSec: number;
  readonly specificEnergyJPerKg: number;
  readonly angularMomentumMci: Vec3;
  readonly isRetrograde: boolean;
  readonly radialSpeedMps: number;
  readonly horizontalSpeedMps: number;
  readonly altitudeM: number;
}

/** Optional search settings for `computeLunarLiftoffWindowSec`. */
export interface LunarLiftoffWindowOptions {
  /** Minimum surface stay wait duration before liftoff (s; default `0`). */
  readonly minStaySec?: number;
  /** Desired Columbia lead phase angle West/ahead of Tranquility Base at liftoff (deg; default `14.5`). */
  readonly targetLeadPhaseDeg?: number;
  /** Maximum forward search window after `tCurSec + minStaySec` (s; default `14,400` = 4 h). */
  readonly maxSearchSec?: number;
  /** Include lunar J2 oblateness in CSM orbit propagation (default `true`). */
  readonly j2Gravity?: boolean;
}

/** Solved optimal lunar liftoff window aligned with live orbiting CSM-107 Columbia. */
export interface LunarLiftoffWindowPlan {
  /** Optimal lunar liftoff mission time (s). */
  readonly tLiftoffSec: number;
  /** Wait duration `tLiftoffSec - tCurSec` (s). */
  readonly waitDurationSec: number;
  /** Columbia phase angle ahead/West of Tranquility Base at `tLiftoffSec` (deg). */
  readonly csmPhaseAtLiftoffDeg: number;
  /** Predicted CSM-107 Columbia MCI position at `tLiftoffSec` (m). */
  readonly csmPosAtLiftoffMciM: Vec3;
  /** Predicted CSM-107 Columbia MCI velocity at `tLiftoffSec` (m / s). */
  readonly csmVelAtLiftoffMciMps: Vec3;
  /** Unit orbital angular momentum normal of Columbia in `MOON_INERTIAL`. */
  readonly orbitPlaneNormalMci: Vec3;
  /** Columbia's exact orbital plane normal transformed into `MOON_TRANQUILITY_ENU` at `tLiftoffSec`. */
  readonly orbitPlaneNormalEnuAtLiftoff: Vec3;
}

/** Zero-reset Ascent Stage state converted from `MOON_TRANQUILITY_ENU` to `MOON_INERTIAL` (MCI). */
export interface LunarOrbitAscentState {
  readonly missionTimeSec: number;
  readonly getSec: number;
  readonly positionMciM: Vec3;
  readonly velocityMciMps: Vec3;
  readonly attitudeMci: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly apsPropellantKg: number;
  readonly rcsPropellantKg: number;
  readonly totalMassKg: number;
}

/** Relative rendezvous radar, LOS, elevation, phase, and orbital geometry in `MOON_INERTIAL`. */
export interface RendezvousGeometryMci {
  readonly csmRangeM: number;
  readonly csmRangeRateMps: number;
  readonly csmElevationDeg: number;
  readonly csmPhaseAngleDeg: number;
  readonly csmAltitudeM: number;
  readonly eagleAltitudeM: number;
  readonly deltaAltitudeM: number;
  readonly radarLocked: boolean;
  readonly losClearOfMoon: boolean;
  readonly relativeInclinationDeg: number;
  readonly eagleOrbit: LunarOrbitalElementsMci;
  readonly csmOrbit: LunarOrbitalElementsMci;
}

/** Computed Concentric Sequence Initiation (`CSI`) burn plan in `MOON_INERTIAL`. */
export interface CsiBurnPlanMci {
  readonly deltaVMciMps: Vec3;
  readonly deltaVMagMps: number;
  readonly targetBurnAttitudeMci: Quat;
  readonly estimatedBurnSec: number;
  readonly targetCoellipticAltM: number;
  readonly coastToCdhSec: number;
}

/** Computed Constant Delta Height (`CDH`) circularization & plane-matching burn plan in `MOON_INERTIAL`. */
export interface CdhBurnPlanMci {
  readonly deltaVMciMps: Vec3;
  readonly deltaVMagMps: number;
  readonly targetBurnAttitudeMci: Quat;
  readonly estimatedBurnSec: number;
  readonly coellipticAltM: number;
  readonly deltaAltitudeM: number;
  readonly outOfPlaneDvMps: number;
  readonly estimatedCoastToTpiSec: number;
}

/** Computed Terminal Phase Initiation (`TPI`) Lambert + full-gravity intercept burn plan in `MOON_INERTIAL`. */
export interface TpiBurnPlanMci {
  readonly deltaVMciMps: Vec3;
  readonly deltaVMagMps: number;
  readonly targetBurnAttitudeMci: Quat;
  readonly estimatedBurnSec: number;
  readonly transferDurationSec: number;
  readonly transferAngleRad: number;
  readonly predictedInterceptPosMciM: Vec3;
  readonly predictedMissDistanceM: number;
  readonly predictedArrivalRelVelMciMps: Vec3;
  readonly predictedBrakingDvMps: number;
  readonly shootingIterations: number;
}

/** Computed midcourse intercept refinement trim (`MC-1` / `MC-2`) in `MOON_INERTIAL`. */
export interface MidcourseRendezvousTrimMci {
  readonly deltaVMciMps: Vec3;
  readonly deltaVMagMps: number;
  readonly targetBurnAttitudeMci: Quat;
  readonly estimatedBurnSec: number;
  readonly timeToInterceptSec: number;
  readonly predictedMissDistanceM: number;
}

/** Computed Terminal Phase Finalization (`TPF`) braking & docking closure guidance in `MOON_INERTIAL`. */
export interface TpfBrakingPlanMci {
  readonly deltaVMciMps: Vec3;
  readonly deltaVMagMps: number;
  readonly targetBurnAttitudeMci: Quat;
  readonly rangeM: number;
  readonly relativeSpeedMps: number;
  readonly currentClosureSpeedMps: number;
  readonly targetClosureSpeedMps: number;
  readonly lateralSpeedMps: number;
  readonly phaseRecommendation: "TPF_BRAKING" | "LUNAR_DOCKING" | "DOCKED";
}

/** Calibrated standalone orbital preset state bundle for Stage 4 jump-in presets. */
export interface AscentRendezvousPresetBundle {
  readonly preset: AscentScenarioPreset;
  readonly missionTimeSec: number;
  readonly getSec: number;
  readonly moonPlane: MoonOrbitPlane;
  readonly siteEpochLonRad: number;
  readonly lmPosMciM: Vec3;
  readonly lmVelMciMps: Vec3;
  readonly lmAttMci: Quat;
  readonly csmPosMciM: Vec3;
  readonly csmVelMciMps: Vec3;
  readonly csmAttMci: Quat;
  readonly lmApsPropKg: number;
  readonly lmRcsPropKg: number;
}

// ---------------------------------------------------------------------------
// 1. MCI Lunar Gravity + J2 & Exact RK4 Orbital Propagator
// ---------------------------------------------------------------------------

/**
 * Compute Moon-centered inertial (`MOON_INERTIAL`) gravitational acceleration with optional
 * lunar J2 oblateness harmonic about `moonPlane.basisZ` (exact match to `computeLunarGravityEnu`).
 */
export function computeLunarGravityMci(
  posMciM: Vec3,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  j2Gravity = true
): Vec3 {
  const rx = posMciM[0];
  const ry = posMciM[1];
  const rz = posMciM[2];
  const r2 = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(r2);
  if (!Number.isFinite(r) || r < 1e3) {
    return ZERO_VEC3;
  }

  const invR3 = -MOON_MU / (r2 * r);
  let ax = rx * invR3;
  let ay = ry * invR3;
  let az = rz * invR3;

  if (j2Gravity) {
    const r5 = r2 * r2 * r;
    const [px, py, pz] = moonPlane.basisZ;
    const zp = rx * px + ry * py + rz * pz;
    const sinLatSq = (zp * zp) / r2;
    const coeff = -1.5 * MOON_J2 * ((MOON_MU * MOON_RADIUS * MOON_RADIUS) / r5);
    const radialScale = 1 - 5 * sinLatSq;
    const poleScale = 2 * zp;
    ax += coeff * (radialScale * rx + poleScale * px);
    ay += coeff * (radialScale * ry + poleScale * py);
    az += coeff * (radialScale * rz + poleScale * pz);
  }

  return [ax, ay, az];
}

/** Advance a spacecraft state in `MOON_INERTIAL` by `dtSec` using RK4 (with optional constant thrust acceleration). */
export function stepMciOrbitalBody(
  posMciM: Vec3,
  velMciMps: Vec3,
  dtSec: number,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  j2Gravity = true,
  thrustAccelMciMps2: Vec3 = ZERO_VEC3,
  maxStepSec = 10.0
): { readonly posMciM: Vec3; readonly velMciMps: Vec3 } {
  const safeDt = finiteNonNeg(dtSec);
  if (safeDt <= 1e-12) {
    return { posMciM, velMciMps };
  }
  const hasThrust = vecNorm(thrustAccelMciMps2) > 0;
  const substeps = Math.max(1, Math.ceil(safeDt / Math.max(0.05, maxStepSec)));
  const h = safeDt / substeps;
  const halfH = 0.5 * h;

  let pos = posMciM;
  let vel = velMciMps;

  for (let i = 0; i < substeps; i++) {
    const g1 = computeLunarGravityMci(pos, moonPlane, j2Gravity);
    const a1 = hasThrust ? vecAdd(g1, thrustAccelMciMps2) : g1;

    const p2 = vecAddScaled(pos, vel, halfH);
    const v2 = vecAddScaled(vel, a1, halfH);
    const g2 = computeLunarGravityMci(p2, moonPlane, j2Gravity);
    const a2 = hasThrust ? vecAdd(g2, thrustAccelMciMps2) : g2;

    const p3 = vecAddScaled(pos, v2, halfH);
    const v3 = vecAddScaled(vel, a2, halfH);
    const g3 = computeLunarGravityMci(p3, moonPlane, j2Gravity);
    const a3 = hasThrust ? vecAdd(g3, thrustAccelMciMps2) : g3;

    const p4 = vecAddScaled(pos, v3, h);
    const v4 = vecAddScaled(vel, a3, h);
    const g4 = computeLunarGravityMci(p4, moonPlane, j2Gravity);
    const a4 = hasThrust ? vecAdd(g4, thrustAccelMciMps2) : g4;

    pos = rk4CombineVec3(pos, vel, v2, v3, v4, h);
    vel = rk4CombineVec3(vel, a1, a2, a3, a4, h);
  }

  return { posMciM: pos, velMciMps: vel };
}

/** Compute osculating 2-body selenocentric orbital elements in `MOON_INERTIAL` (MCI). */
export function computeLunarOrbitalElementsMci(
  posMciM: Vec3,
  velMciMps: Vec3,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): LunarOrbitalElementsMci {
  const pos = sanitizeVec3(posMciM, [MOON_RADIUS + 100_000, 0, 0]);
  const vel = sanitizeVec3(velMciMps, ZERO_VEC3);
  const r = Math.max(vecNorm(pos), 1e3);
  const v = vecNorm(vel);
  const uR = vecScale(pos, 1 / r);
  const radialSpeedMps = vecDot(vel, uR);
  const vHorizVec = vecAddScaled(vel, uR, -radialSpeedMps);
  const horizontalSpeedMps = vecNorm(vHorizVec);

  const specificEnergyJPerKg = 0.5 * v * v - MOON_MU / r;
  const hVec = vecCross(pos, vel);
  const hMag = vecNorm(hVec);

  // Eccentricity vector: e = (v x h)/mu - r/||r||
  const eVec = vecSub(vecScale(vecCross(vel, hVec), 1 / MOON_MU), uR);
  const eccentricity = vecNorm(eVec);

  let semiMajorAxisM: number;
  let periluneAltM: number;
  let apoluneAltM: number;
  let periodSec: number;

  if (specificEnergyJPerKg < -1) {
    semiMajorAxisM = -MOON_MU / (2 * specificEnergyJPerKg);
    periluneAltM = semiMajorAxisM * (1 - eccentricity) - MOON_RADIUS;
    apoluneAltM = semiMajorAxisM * (1 + eccentricity) - MOON_RADIUS;
    periodSec = 2 * Math.PI * Math.sqrt(Math.max(1, semiMajorAxisM) ** 3 / MOON_MU);
  } else {
    semiMajorAxisM = Number.POSITIVE_INFINITY;
    const p = (hMag * hMag) / MOON_MU;
    periluneAltM = p / (1 + eccentricity) - MOON_RADIUS;
    apoluneAltM = Number.POSITIVE_INFINITY;
    periodSec = Number.POSITIVE_INFINITY;
  }

  return {
    semiMajorAxisM,
    eccentricity,
    periluneAltM,
    apoluneAltM,
    periodSec,
    specificEnergyJPerKg,
    angularMomentumMci: hVec,
    isRetrograde: vecDot(hVec, moonPlane.basisZ) < 0,
    radialSpeedMps,
    horizontalSpeedMps,
    altitudeM: r - MOON_RADIUS,
  };
}

/** Check whether the straight line segment between two MCI points stays clear of the lunar sphere. */
export function isLunarLosClear(posAMciM: Vec3, posBMciM: Vec3): boolean {
  if (!isFiniteVec3(posAMciM) || !isFiniteVec3(posBMciM)) {
    return false;
  }
  const rA = vecNorm(posAMciM);
  const rB = vecNorm(posBMciM);
  const ab = vecSub(posBMciM, posAMciM);
  const abLenSq = vecDot(ab, ab);
  if (abLenSq < 1e-6) {
    return Number.isFinite(rA) && rA > 0;
  }
  const occultRadiusM = Math.min(MOON_RADIUS, rA, rB) - 1;
  const s = clamp(-vecDot(posAMciM, ab) / abLenSq, 0, 1);
  const closest = vecAddScaled(posAMciM, ab, s);
  return vecNorm(closest) > occultRadiusM;
}

// ---------------------------------------------------------------------------
// 2. Exact Zero-Reset Ascent ENU -> Lunar Orbit MCI Handoff
// ---------------------------------------------------------------------------

/**
 * Exact zero-reset coordinate handoff from `MOON_TRANQUILITY_ENU` (powered ascent insertion)
 * into `MOON_INERTIAL` (MCI) for lunar orbit rendezvous, preserving exact 3D inertial state,
 * body angular velocity, remaining `lmApsPropKg` & `lmRcsPropKg`, total mass, and continuous `GET`.
 */
export function convertAscentStateToLunarOrbitMci(
  ascentState: VehicleState6Dof,
  propTree: Pick<FullVehiclePropellantTree, "lmApsPropKg" | "lmRcsPropKg">,
  moonPlane: MoonOrbitPlane,
  siteEpochLonRad: number
): LunarOrbitAscentState {
  const missionTimeSec = finiteOrZero(ascentState.missionTimeSec);
  const getSec = finiteOrZero(ascentState.getSec);
  const safeSiteEpoch = finiteOrZero(siteEpochLonRad);

  const mci = tranquilityEnuToMoonInertial(
    sanitizeVec3(ascentState.positionEnuM),
    sanitizeVec3(ascentState.velocityEnuMps),
    quatNormalize(ascentState.attitude),
    missionTimeSec,
    moonPlane,
    safeSiteEpoch
  );

  // Convert body angular velocity from rotating MOON_TRANQUILITY_ENU back to inertial MOON_INERTIAL
  const omegaMoonBody = quatInvRotateVec(mci.attitudeMci, vecScale(moonPlane.basisZ, MOON_OMEGA));
  const angularVelocityBodyRadPerSec = vecAdd(
    sanitizeVec3(ascentState.angularVelocityBodyRadPerSec),
    omegaMoonBody
  );

  const apsPropellantKg = finiteNonNeg(propTree.lmApsPropKg);
  const rcsPropellantKg = finiteNonNeg(propTree.lmRcsPropKg);
  const totalMassKg = LM_ASCENT_SPEC.dryMassKg + apsPropellantKg + rcsPropellantKg;

  return {
    missionTimeSec,
    getSec,
    positionMciM: mci.positionMciM,
    velocityMciMps: mci.velocityMciMps,
    attitudeMci: mci.attitudeMci,
    angularVelocityBodyRadPerSec,
    apsPropellantKg,
    rcsPropellantKg,
    totalMassKg,
  };
}

// ---------------------------------------------------------------------------
// 3. Dynamic Lunar Liftoff Window Solver
// ---------------------------------------------------------------------------

/** Compute selenographic inertial longitude in `moonPlane` (rad). */
function getPlaneLonRad(posMciM: Vec3, moonPlane: MoonOrbitPlane): number {
  return Math.atan2(vecDot(posMciM, moonPlane.basisY), vecDot(posMciM, moonPlane.basisX));
}

/**
 * Given the ACTUAL landed LM-5 Eagle position on Tranquility Base (`sitePosEnuM`) and the
 * ACTUAL live orbiting `CSM-107 Columbia` state `(csmPosMci, csmVelMci)` at `tCurSec`,
 * computes the exact future liftoff time `tLiftoffSec` (at or after `tCurSec + minStaySec`)
 * when Columbia is at the optimal lead phase angle (`~14°–18°` West of Tranquility Base) so
 * Eagle's 435 s powered ascent inserts cleanly behind Columbia into the coelliptic corridor.
 */
export function computeLunarLiftoffWindowSec(
  sitePosEnuM: Vec3,
  csmPosMci: Vec3,
  csmVelMci: Vec3,
  tCurSec: number,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  siteEpochLonRad = 0,
  options?: LunarLiftoffWindowOptions
): LunarLiftoffWindowPlan {
  const safeSiteEnu = sanitizeVec3(sitePosEnuM);
  const safeCsmPos = sanitizeVec3(csmPosMci, [
    MOON_RADIUS + LM_ASCENT_SPEC.nominalCsmOrbitAltM,
    0,
    0,
  ]);
  const safeCsmVel = sanitizeVec3(csmVelMci, [
    0,
    -Math.sqrt(MOON_MU / (MOON_RADIUS + LM_ASCENT_SPEC.nominalCsmOrbitAltM)),
    0,
  ]);
  const safeTCur = finiteOrZero(tCurSec);
  const safeSiteEpoch = finiteOrZero(siteEpochLonRad);
  const minStaySec = finiteNonNeg(options?.minStaySec ?? 0);
  const targetLeadPhaseRad =
    clamp(
      Number.isFinite(options?.targetLeadPhaseDeg) ? (options?.targetLeadPhaseDeg as number) : 14.5,
      2.0,
      45.0
    ) * DEG_TO_RAD;
  const maxSearchSec = clamp(finiteNonNeg(options?.maxSearchSec ?? 14_400), 600, 86_400);
  const j2 = options?.j2Gravity ?? true;

  // Determine Columbia orbital direction (retrograde h · basisZ < 0 moves in decreasing longitude)
  const hCsm = vecCross(safeCsmPos, safeCsmVel);
  const isRetrograde = vecDot(hCsm, moonPlane.basisZ) <= 0;

  const evalPhaseAheadRad = (posCsm: Vec3, t: number): number => {
    const siteMci = tranquilityEnuToMoonInertial(
      safeSiteEnu,
      ZERO_VEC3,
      IDENTITY_QUAT,
      t,
      moonPlane,
      safeSiteEpoch
    ).positionMciM;
    const lonSite = getPlaneLonRad(siteMci, moonPlane);
    const lonCsm = getPlaneLonRad(posCsm, moonPlane);
    return isRetrograde ? wrapAngleRad(lonSite - lonCsm) : wrapAngleRad(lonCsm - lonSite);
  };

  // Propagate CSM accurately through minimum surface stay
  const tStart = safeTCur + minStaySec;
  let state = stepMciOrbitalBody(
    safeCsmPos,
    safeCsmVel,
    minStaySec,
    moonPlane,
    j2,
    ZERO_VEC3,
    20.0
  );
  let t = tStart;
  let prevState = state;
  let prevT = t;
  let prevErr = wrapAngleRad(evalPhaseAheadRad(state.posMciM, t) - targetLeadPhaseRad);

  const scanStepSec = 20.0;
  let foundBracket = false;
  let bestT = t;
  let bestState = state;
  let bestAbsErr = Math.abs(prevErr);

  // If already right at target lead phase at tStart, return immediately
  if (bestAbsErr < 0.05 * DEG_TO_RAD) {
    foundBracket = true;
  }

  const maxSteps = Math.ceil(maxSearchSec / scanStepSec);
  for (let i = 0; i < maxSteps && !foundBracket; i++) {
    const nextState = stepMciOrbitalBody(
      state.posMciM,
      state.velMciMps,
      scanStepSec,
      moonPlane,
      j2,
      ZERO_VEC3,
      10.0
    );
    const nextT = t + scanStepSec;
    const nextErr = wrapAngleRad(evalPhaseAheadRad(nextState.posMciM, nextT) - targetLeadPhaseRad);

    if (Math.abs(nextErr) < bestAbsErr) {
      bestAbsErr = Math.abs(nextErr);
      bestT = nextT;
      bestState = nextState;
    }

    // Detect clean upward zero-crossing (Columbia sweeps ahead past targetLeadPhaseRad, avoiding +/-pi wrap)
    if (prevErr <= 0 && nextErr >= 0 && nextErr - prevErr < Math.PI) {
      // Bisection refinement to < 0.05 s precision
      let loT = prevT;
      let hiT = nextT;
      let loState = prevState;
      let loErr = prevErr;
      for (let b = 0; b < 14; b++) {
        const midT = 0.5 * (loT + hiT);
        const midState = stepMciOrbitalBody(
          loState.posMciM,
          loState.velMciMps,
          midT - loT,
          moonPlane,
          j2,
          ZERO_VEC3,
          5.0
        );
        const midErr = wrapAngleRad(evalPhaseAheadRad(midState.posMciM, midT) - targetLeadPhaseRad);
        if ((loErr <= 0 && midErr >= 0) || Math.abs(midErr) < 1e-6) {
          hiT = midT;
          bestT = midT;
          bestState = midState;
        } else {
          loT = midT;
          loState = midState;
          loErr = midErr;
          bestT = midT;
          bestState = midState;
        }
      }
      foundBracket = true;
      break;
    }

    prevState = nextState;
    prevT = nextT;
    prevErr = nextErr;
    state = nextState;
    t = nextT;
  }

  const csmPhaseAtLiftoffDeg = evalPhaseAheadRad(bestState.posMciM, bestT) * RAD_TO_DEG;
  const orbitPlaneNormalMci = vecNormalize(
    vecCross(bestState.posMciM, bestState.velMciMps),
    vecScale(moonPlane.basisZ, -1)
  );
  const basisAtLiftoff = getTranquilityBasisMci(bestT, moonPlane, safeSiteEpoch);
  const orbitPlaneNormalEnuAtLiftoff = vecNormalize(
    mat3MulVec(mat3Transpose(basisAtLiftoff.rotMatEnuToMci), orbitPlaneNormalMci),
    [0, -1, 0]
  );

  return {
    tLiftoffSec: bestT,
    waitDurationSec: Math.max(0, bestT - safeTCur),
    csmPhaseAtLiftoffDeg,
    csmPosAtLiftoffMciM: bestState.posMciM,
    csmVelAtLiftoffMciMps: bestState.velMciMps,
    orbitPlaneNormalMci,
    orbitPlaneNormalEnuAtLiftoff,
  };
}

// ---------------------------------------------------------------------------
// 4. Rendezvous Geometry & Radar Lock Telemetry
// ---------------------------------------------------------------------------

/**
 * Compute exact relative rendezvous geometry between LM-5 Eagle and CSM-107 Columbia
 * in `MOON_INERTIAL` (MCI): range, range rate, LOS elevation angle above Eagle's local
 * horizontal, retrograde orbital phase angle, altitude separation, radar lock, and orbits.
 */
export function computeRendezvousGeometryMci(
  lmPosMci: Vec3,
  lmVelMci: Vec3,
  csmPosMci: Vec3,
  csmVelMci: Vec3,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): RendezvousGeometryMci {
  const pLm = sanitizeVec3(lmPosMci, [MOON_RADIUS + 82_000, 0, 0]);
  const vLm = sanitizeVec3(lmVelMci, ZERO_VEC3);
  const pCsm = sanitizeVec3(csmPosMci, [MOON_RADIUS + 110_000, 0, 0]);
  const vCsm = sanitizeVec3(csmVelMci, ZERO_VEC3);

  const relPos = vecSub(pCsm, pLm);
  const relVel = vecSub(vCsm, vLm);
  const csmRangeM = vecNorm(relPos);
  const csmRangeRateMps = csmRangeM > 1e-6 ? vecDot(relPos, relVel) / csmRangeM : 0;

  const eagleOrbit = computeLunarOrbitalElementsMci(pLm, vLm, moonPlane);
  const csmOrbit = computeLunarOrbitalElementsMci(pCsm, vCsm, moonPlane);

  const eagleAltitudeM = eagleOrbit.altitudeM;
  const csmAltitudeM = csmOrbit.altitudeM;
  const deltaAltitudeM = csmAltitudeM - eagleAltitudeM;

  // Local radial Up and in-plane forward horizontal unit vectors at Eagle.
  // When horizontal speed is small (e.g. SURFACE_STAY or early VERTICAL_RISE where lunar rotation
  // is slightly Eastward), anchor forward to Columbia's orbital plane so elevation stays continuous.
  const uR = vecNormalize(pLm, moonPlane.basisX);
  const vHoriz = vecAddScaled(vLm, uR, -vecDot(vLm, uR));
  const hLmHat = vecNormalize(eagleOrbit.angularMomentumMci, vecScale(moonPlane.basisZ, -1));
  const hCsmHat = vecNormalize(csmOrbit.angularMomentumMci, vecScale(moonPlane.basisZ, -1));
  const fallbackFwd = vecNormalize(vecCross(vecScale(moonPlane.basisZ, -1), uR), moonPlane.basisY);
  const csmPlaneFwd = vecNormalize(vecCross(hCsmHat, uR), fallbackFwd);
  const uFwd = vecNorm(vHoriz) >= 50 ? vecNormalize(vHoriz, csmPlaneFwd) : csmPlaneFwd;

  const losUp = vecDot(relPos, uR);
  const losFwd = vecDot(relPos, uFwd);
  const csmElevationDeg = csmRangeM > 1e-6 ? Math.atan2(losUp, losFwd) * RAD_TO_DEG : 0;

  // Phase angle of Columbia ahead of Eagle in the orbital plane (positive = Columbia ahead)
  const lonLm = getPlaneLonRad(pLm, moonPlane);
  const lonCsm = getPlaneLonRad(pCsm, moonPlane);
  const phaseRad = csmOrbit.isRetrograde
    ? wrapAngleRad(lonLm - lonCsm)
    : wrapAngleRad(lonCsm - lonLm);
  const csmPhaseAngleDeg = phaseRad * RAD_TO_DEG;

  const losClearOfMoon = isLunarLosClear(pLm, pCsm);
  const radarLocked = csmRangeM <= RENDEZVOUS_RADAR_MAX_RANGE_M && losClearOfMoon;

  const relativeInclinationDeg = Math.acos(clamp(vecDot(hLmHat, hCsmHat), -1, 1)) * RAD_TO_DEG;

  return {
    csmRangeM,
    csmRangeRateMps,
    csmElevationDeg,
    csmPhaseAngleDeg,
    csmAltitudeM,
    eagleAltitudeM,
    deltaAltitudeM,
    radarLocked,
    losClearOfMoon,
    relativeInclinationDeg,
    eagleOrbit,
    csmOrbit,
  };
}

// ---------------------------------------------------------------------------
// 5. CSI & CDH Coelliptic Rendezvous Burn Solvers
// ---------------------------------------------------------------------------

/**
 * Compute the **Concentric Sequence Initiation (`CSI`)** burn vector in `MOON_INERTIAL`
 * at Eagle's first apolune (~85–87 km) to raise perilune into the coelliptic transfer
 * corridor `Δh` below live orbiting CSM-107 Columbia.
 */
export function computeCsiBurnPlanMci(
  lmPosMci: Vec3,
  lmVelMci: Vec3,
  csmPosMci: Vec3,
  csmVelMci: Vec3,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  vehicleMassKg: number = LM_ASCENT_SPEC.dryMassKg + 350
): CsiBurnPlanMci {
  const pLm = sanitizeVec3(lmPosMci, [MOON_RADIUS + 85_000, 0, 0]);
  const vLm = sanitizeVec3(lmVelMci, ZERO_VEC3);
  const pCsm = sanitizeVec3(csmPosMci, [MOON_RADIUS + LM_ASCENT_SPEC.nominalCsmOrbitAltM, 0, 0]);
  const vCsm = sanitizeVec3(csmVelMci, ZERO_VEC3);

  const r1 = Math.max(vecNorm(pLm), MOON_RADIUS + 5_000);
  const csmOrbit = computeLunarOrbitalElementsMci(pCsm, vCsm, moonPlane);
  const csmRefAltM = Number.isFinite(csmOrbit.semiMajorAxisM)
    ? csmOrbit.semiMajorAxisM - MOON_RADIUS
    : csmOrbit.altitudeM;

  // Target coelliptic altitude ~27.8 km below live CSM orbit (clamped safely for 95..130 km CSM orbits)
  const targetCoellipticAltM = clamp(
    csmRefAltM - LM_ASCENT_SPEC.coellipticDeltaAltM,
    45_000,
    Math.max(45_000, csmRefAltM - 15_000)
  );
  const r2 = MOON_RADIUS + targetCoellipticAltM;

  const uR = vecNormalize(pLm, moonPlane.basisX);
  const vHoriz = vecAddScaled(vLm, uR, -vecDot(vLm, uR));
  const fallbackT = vecNormalize(vecCross(vecScale(moonPlane.basisZ, -1), uR), moonPlane.basisY);
  const uT = vecNormalize(vHoriz, fallbackT);

  const aCsi = 0.5 * (r1 + r2);
  const vTarget = Math.sqrt(Math.max(0, MOON_MU * (2 / r1 - 1 / aCsi)));
  const vDesired = vecScale(uT, vTarget);
  const deltaVMciMps = vecSub(vDesired, vLm);
  const deltaVMagMps = vecNorm(deltaVMciMps);

  const coastToCdhSec = Math.PI * Math.sqrt(aCsi ** 3 / MOON_MU);
  const targetBurnAttitudeMci = buildCislunarAttitude(
    deltaVMagMps > 1e-4 ? deltaVMciMps : uT,
    moonPlane.basisZ
  );

  return {
    deltaVMciMps,
    deltaVMagMps,
    targetBurnAttitudeMci,
    estimatedBurnSec: estimateFiniteBurnDurationSec(deltaVMagMps, vehicleMassKg),
    targetCoellipticAltM,
    coastToCdhSec,
  };
}

/**
 * Compute the **Constant Delta Height (`CDH`)** burn vector in `MOON_INERTIAL` half an orbit
 * after CSI to circularize Eagle's orbit at constant `Δh` below Columbia AND match Columbia's
 * exact orbital plane (`relativeInclination -> 0`).
 */
export function computeCdhBurnPlanMci(
  lmPosMci: Vec3,
  lmVelMci: Vec3,
  csmPosMci: Vec3,
  csmVelMci: Vec3,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  vehicleMassKg: number = LM_ASCENT_SPEC.dryMassKg + 330
): CdhBurnPlanMci {
  const pLm = sanitizeVec3(lmPosMci, [MOON_RADIUS + 82_000, 0, 0]);
  const vLm = sanitizeVec3(lmVelMci, ZERO_VEC3);
  const pCsm = sanitizeVec3(csmPosMci, [MOON_RADIUS + LM_ASCENT_SPEC.nominalCsmOrbitAltM, 0, 0]);
  const vCsm = sanitizeVec3(csmVelMci, ZERO_VEC3);

  const r1 = Math.max(vecNorm(pLm), MOON_RADIUS + 5_000);
  const uR = vecNormalize(pLm, moonPlane.basisX);

  // Align velocity tangent directly into CSM-107 Columbia's orbital plane normal (h_csm = r_csm x v_csm)
  const hCsmHat = vecNormalize(vecCross(pCsm, vCsm), vecScale(moonPlane.basisZ, -1));
  const uT = vecNormalize(vecCross(hCsmHat, uR), vecNormalize(vLm, moonPlane.basisY));

  // J2-compensated circular speed at r1 keeps coelliptic Δh flat across the full lunar orbit
  const j2Factor = 1 + 1.5 * MOON_J2 * (MOON_RADIUS / r1) ** 2;
  const vCirc = Math.sqrt((MOON_MU / r1) * j2Factor);
  const vDesired = vecScale(uT, vCirc);
  const deltaVMciMps = vecSub(vDesired, vLm);
  const deltaVMagMps = vecNorm(deltaVMciMps);
  const outOfPlaneDvMps = Math.abs(vecDot(deltaVMciMps, hCsmHat));

  const coellipticAltM = r1 - MOON_RADIUS;
  const csmOrbit = computeLunarOrbitalElementsMci(pCsm, vCsm, moonPlane);
  const rCsm = Number.isFinite(csmOrbit.semiMajorAxisM) ? csmOrbit.semiMajorAxisM : vecNorm(pCsm);
  const deltaAltitudeM = rCsm - r1;

  // Estimate coast time until Columbia reaches 26.6 deg TPI elevation angle
  const geom = computeRendezvousGeometryMci(pLm, vDesired, pCsm, vCsm, moonPlane);
  const tpiElevRad = LM_ASCENT_SPEC.tpiElevationDeg * DEG_TO_RAD;
  const sinGamma = clamp((r1 / Math.max(rCsm, r1 + 1_000)) * Math.cos(tpiElevRad), -1, 1);
  const tpiPhaseRad = Math.max(0.005, 0.5 * Math.PI - tpiElevRad - Math.asin(sinGamma));
  const nLm = Math.sqrt(MOON_MU / r1 ** 3);
  const nCsm = Math.sqrt(MOON_MU / rCsm ** 3);
  const catchupRate = Math.max(1e-7, nLm - nCsm);
  const currentPhaseRad = geom.csmPhaseAngleDeg * DEG_TO_RAD;
  const phaseToCloseRad =
    currentPhaseRad >= tpiPhaseRad
      ? currentPhaseRad - tpiPhaseRad
      : currentPhaseRad + 2 * Math.PI - tpiPhaseRad;
  const estimatedCoastToTpiSec = phaseToCloseRad / catchupRate;

  const targetBurnAttitudeMci = buildCislunarAttitude(
    deltaVMagMps > 1e-4 ? deltaVMciMps : uT,
    moonPlane.basisZ
  );

  return {
    deltaVMciMps,
    deltaVMagMps,
    targetBurnAttitudeMci,
    estimatedBurnSec: estimateFiniteBurnDurationSec(deltaVMagMps, vehicleMassKg),
    coellipticAltM,
    deltaAltitudeM,
    outOfPlaneDvMps,
    estimatedCoastToTpiSec,
  };
}

// ---------------------------------------------------------------------------
// 6. Universal-Variable 2-Body Lambert Solver & Full-Gravity TPI / Midcourse Solvers
// ---------------------------------------------------------------------------

/** Stumpff function `C(z)` with Taylor guard near `z = 0`. */
function stumpffC(z: number): number {
  if (z > 1e-6) {
    const s = Math.sqrt(z);
    return (1 - Math.cos(s)) / z;
  }
  if (z < -1e-6) {
    const s = Math.sqrt(-z);
    return (Math.cosh(s) - 1) / -z;
  }
  return 0.5 - z / 24 + (z * z) / 720;
}

/** Stumpff function `S(z)` with Taylor guard near `z = 0`. */
function stumpffS(z: number): number {
  if (z > 1e-6) {
    const s = Math.sqrt(z);
    return (s - Math.sin(s)) / (s * s * s);
  }
  if (z < -1e-6) {
    const s = Math.sqrt(-z);
    return (Math.sinh(s) - s) / (s * s * s);
  }
  return 1 / 6 - z / 120 + (z * z) / 5040;
}

/**
 * Solve the 2-body Universal-Variable Lambert boundary-value problem `(r1, r2, tofSec)`
 * in the orbital sense defined by `orbitNormalHat` (`(r1 x r2) · orbitNormalHat >= 0` -> short way).
 */
export function solveLambertUniversalMci(
  r1Vec: Vec3,
  r2Vec: Vec3,
  tofSec: number,
  orbitNormalHat: Vec3,
  mu: number = MOON_MU
): { readonly v1: Vec3; readonly v2: Vec3 } | null {
  if (
    !isFiniteVec3(r1Vec) ||
    !isFiniteVec3(r2Vec) ||
    !isFiniteVec3(orbitNormalHat) ||
    !Number.isFinite(tofSec) ||
    tofSec <= 1e-3 ||
    !Number.isFinite(mu) ||
    mu <= 0
  ) {
    return null;
  }
  const r1 = vecNorm(r1Vec);
  const r2 = vecNorm(r2Vec);
  if (r1 < 1e3 || r2 < 1e3 || vecNorm(orbitNormalHat) < 1e-12) return null;

  const cosDeltaNu = clamp(vecDot(r1Vec, r2Vec) / (r1 * r2), -1, 1);
  const cross = vecCross(r1Vec, r2Vec);
  const shortWay = vecDot(cross, orbitNormalHat) >= 0;
  const sinMag = Math.sqrt(Math.max(0, 1 - cosDeltaNu * cosDeltaNu));
  const sinDeltaNu = shortWay ? sinMag : -sinMag;

  const denom = 1 - cosDeltaNu;
  if (denom < 1e-12 || Math.abs(sinDeltaNu) < 1e-12) {
    return null;
  }
  const A = sinDeltaNu * Math.sqrt((r1 * r2) / denom);
  if (!Number.isFinite(A) || Math.abs(A) < 1e-9) {
    return null;
  }

  const sqrtMu = Math.sqrt(mu);

  const evalT = (z: number): { readonly t: number; readonly y: number } | null => {
    const C = stumpffC(z);
    const S = stumpffS(z);
    if (!Number.isFinite(C) || !Number.isFinite(S) || C <= 1e-15) return null;
    const sqrtC = Math.sqrt(C);
    const y = r1 + r2 + (A * (z * S - 1)) / sqrtC;
    if (!Number.isFinite(y) || y <= 1e-9) return null;
    const x = Math.sqrt(y / C);
    const t = (x * x * x * S + A * Math.sqrt(y)) / sqrtMu;
    if (!Number.isFinite(t) || t < 0) return null;
    return { t, y };
  };

  // Anchor bracketing at parabolic z = 0 where y(0) > 0 for every Δν in (0, 2π) \ {π}
  const ev0 = evalT(0);
  if (!ev0) return null;

  const Z_MAX = 4 * Math.PI * Math.PI;
  let zLo = 0;
  let zHi = 0;
  let bracketed = false;

  if (Math.abs(ev0.t - tofSec) <= 1e-9 * Math.max(1, tofSec)) {
    bracketed = true;
  } else if (tofSec > ev0.t) {
    // Elliptic branch: z in (0, 4*pi^2)
    zLo = 0;
    let zValid = 0;
    let step = 1.0;
    for (let i = 0; i < 64; i++) {
      const zTry = zValid + step < Z_MAX - 1e-6 ? zValid + step : 0.5 * (zValid + Z_MAX);
      const evTry = evalT(zTry);
      if (!evTry) {
        // Step back toward zValid if approaching a y = 0 or C = 0 asymptote
        let lo = zValid;
        let hi = zTry;
        for (let b = 0; b < 40; b++) {
          const mid = 0.5 * (lo + hi);
          const evMid = evalT(mid);
          if (!evMid) {
            hi = mid;
          } else {
            lo = mid;
            zValid = mid;
            if (evMid.t >= tofSec) {
              zHi = mid;
              bracketed = true;
              break;
            }
          }
        }
        break;
      }
      if (evTry.t >= tofSec) {
        zHi = zTry;
        bracketed = true;
        break;
      }
      zLo = zTry;
      zValid = zTry;
      step *= 2;
    }
  } else {
    // Hyperbolic branch: z < 0
    zHi = 0;
    let zValid = 0;
    let step = 1.0;
    for (let i = 0; i < 64; i++) {
      const zTry = zValid - step;
      if (zTry < -1_000) break;
      const evTry = evalT(zTry);
      if (!evTry) {
        // For A > 0, bisect inside the y > 0 boundary where t(z) -> 0+
        let bad = zTry;
        let good = zValid;
        for (let b = 0; b < 56; b++) {
          const mid = 0.5 * (bad + good);
          const evMid = evalT(mid);
          if (!evMid) {
            bad = mid;
          } else if (evMid.t <= tofSec) {
            zLo = mid;
            bracketed = true;
            break;
          } else {
            good = mid;
            zHi = mid;
          }
        }
        break;
      }
      if (evTry.t <= tofSec) {
        zLo = zTry;
        bracketed = true;
        break;
      }
      zHi = zTry;
      zValid = zTry;
      step *= 2;
    }
  }

  if (!bracketed) return null;

  let ev: { readonly t: number; readonly y: number } | null = evalT(0.5 * (zLo + zHi)) ?? ev0;

  // Safeguarded bisection to sub-microsecond accuracy
  for (let iter = 0; iter < 80; iter++) {
    const mid = 0.5 * (zLo + zHi);
    const evMid = evalT(mid);
    if (!evMid) {
      if (A > 0) {
        zLo = mid;
      } else {
        zHi = mid;
      }
      continue;
    }
    const err = evMid.t - tofSec;
    ev = evMid;
    if (Math.abs(err) <= 1e-9 * Math.max(1, tofSec) || zHi - zLo < 1e-13) {
      break;
    }
    if (err < 0) {
      zLo = mid;
    } else {
      zHi = mid;
    }
  }

  if (!ev || Math.abs(ev.t - tofSec) > 1e-3 * Math.max(1, tofSec)) {
    return null;
  }
  const f = 1 - ev.y / r1;
  const g = A * Math.sqrt(ev.y / mu);
  const gDot = 1 - ev.y / r2;
  if (!Number.isFinite(g) || Math.abs(g) < 1e-9) return null;

  const v1 = vecScale(vecSub(r2Vec, vecScale(r1Vec, f)), 1 / g);
  const v2 = vecScale(vecSub(vecScale(r2Vec, gDot), r1Vec), 1 / g);
  if (!isFiniteVec3(v1) || !isFiniteVec3(v2)) return null;
  return { v1, v2 };
}

/**
 * Refine an initial intercept velocity `v1Guess` via 3D Newton shooting under exact lunar
 * MCI gravity (+ J2) so Eagle intercepts `targetPosMci` at `t + tofSec` to sub-meter accuracy.
 */
function refineInterceptShootingMci(
  lmPosMci: Vec3,
  v1Guess: Vec3,
  targetPosMci: Vec3,
  tofSec: number,
  moonPlane: MoonOrbitPlane,
  j2Gravity: boolean,
  maxIterations = 5
): {
  readonly v1: Vec3;
  readonly endPosMci: Vec3;
  readonly endVelMci: Vec3;
  readonly missDistanceM: number;
  readonly iterations: number;
} {
  let v1 = v1Guess;
  let prop = stepMciOrbitalBody(lmPosMci, v1, tofSec, moonPlane, j2Gravity, ZERO_VEC3, 15.0);
  let err = vecSub(prop.posMciM, targetPosMci);
  let miss = vecNorm(err);
  let iterations = 0;

  const eps = 0.02; // m/s finite difference step

  for (let iter = 0; iter < maxIterations; iter++) {
    if (miss < 0.5) break;
    iterations = iter + 1;

    const pX = stepMciOrbitalBody(
      lmPosMci,
      [v1[0] + eps, v1[1], v1[2]],
      tofSec,
      moonPlane,
      j2Gravity,
      ZERO_VEC3,
      15.0
    ).posMciM;
    const pY = stepMciOrbitalBody(
      lmPosMci,
      [v1[0], v1[1] + eps, v1[2]],
      tofSec,
      moonPlane,
      j2Gravity,
      ZERO_VEC3,
      15.0
    ).posMciM;
    const pZ = stepMciOrbitalBody(
      lmPosMci,
      [v1[0], v1[1], v1[2] + eps],
      tofSec,
      moonPlane,
      j2Gravity,
      ZERO_VEC3,
      15.0
    ).posMciM;

    const jMat: Mat3 = [
      (pX[0] - prop.posMciM[0]) / eps,
      (pY[0] - prop.posMciM[0]) / eps,
      (pZ[0] - prop.posMciM[0]) / eps,
      (pX[1] - prop.posMciM[1]) / eps,
      (pY[1] - prop.posMciM[1]) / eps,
      (pZ[1] - prop.posMciM[1]) / eps,
      (pX[2] - prop.posMciM[2]) / eps,
      (pY[2] - prop.posMciM[2]) / eps,
      (pZ[2] - prop.posMciM[2]) / eps,
    ];

    let stepDv: Vec3;
    try {
      const jInv = invertMat3(jMat);
      stepDv = mat3MulVec(jInv, err);
    } catch {
      break;
    }

    // Clamp single Newton correction step for robustness
    const stepMag = vecNorm(stepDv);
    if (!Number.isFinite(stepMag)) break;
    if (stepMag > 40) {
      stepDv = vecScale(stepDv, 40 / stepMag);
    }

    const candV1 = vecSub(v1, stepDv);
    const candProp = stepMciOrbitalBody(
      lmPosMci,
      candV1,
      tofSec,
      moonPlane,
      j2Gravity,
      ZERO_VEC3,
      15.0
    );
    const candErr = vecSub(candProp.posMciM, targetPosMci);
    const candMiss = vecNorm(candErr);
    if (candMiss < miss) {
      v1 = candV1;
      prop = candProp;
      err = candErr;
      miss = candMiss;
    } else {
      break;
    }
  }

  return {
    v1,
    endPosMci: prop.posMciM,
    endVelMci: prop.velMciMps,
    missDistanceM: miss,
    iterations,
  };
}

/**
 * Compute the **Terminal Phase Initiation (`TPI`)** intercept burn vector in `MOON_INERTIAL`
 * using the 2-body universal-variable Lambert solver followed by iterative full-gravity (+ J2)
 * shooting refinement, yielding sub-meter predicted intercept accuracy over the classic `130°`
 * Apollo 11 transfer arc.
 */
export function computeTpiBurnPlanMci(
  lmPosMci: Vec3,
  lmVelMci: Vec3,
  csmPosMci: Vec3,
  csmVelMci: Vec3,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  transferAngleRad: number = APOLLO11_TPI_TRANSFER_ANGLE_RAD,
  options?: { readonly vehicleMassKg?: number; readonly j2Gravity?: boolean }
): TpiBurnPlanMci {
  const pLm = sanitizeVec3(lmPosMci, [MOON_RADIUS + 82_200, 0, 0]);
  const vLm = sanitizeVec3(lmVelMci, ZERO_VEC3);
  const pCsm = sanitizeVec3(csmPosMci, [MOON_RADIUS + LM_ASCENT_SPEC.nominalCsmOrbitAltM, 0, 0]);
  const vCsm = sanitizeVec3(csmVelMci, ZERO_VEC3);
  const j2 = options?.j2Gravity ?? true;
  const massKg = options?.vehicleMassKg ?? LM_ASCENT_SPEC.dryMassKg + 310;

  const safeTransferAngle = clamp(
    Number.isFinite(transferAngleRad) ? transferAngleRad : APOLLO11_TPI_TRANSFER_ANGLE_RAD,
    30 * DEG_TO_RAD,
    170 * DEG_TO_RAD
  );

  const csmOrbit = computeLunarOrbitalElementsMci(pCsm, vCsm, moonPlane);
  const aCsm = Number.isFinite(csmOrbit.semiMajorAxisM) ? csmOrbit.semiMajorAxisM : vecNorm(pCsm);
  const nCsm = Math.sqrt(MOON_MU / Math.max(MOON_RADIUS, aCsm) ** 3);
  const tofSec = clamp(safeTransferAngle / nCsm, 300, 5_000);

  // Propagate CSM-107 Columbia forward by tofSec under exact lunar MCI gravity (+ J2)
  const csmFuture = stepMciOrbitalBody(pCsm, vCsm, tofSec, moonPlane, j2, ZERO_VEC3, 15.0);

  // Initial guess from universal-variable 2-body Lambert solver
  const orbitNormalHat = vecNormalize(vecCross(pCsm, vCsm), vecScale(moonPlane.basisZ, -1));
  const lambert = solveLambertUniversalMci(pLm, csmFuture.posMciM, tofSec, orbitNormalHat, MOON_MU);
  const v1Initial = lambert ? lambert.v1 : vLm;

  // Iterative full-gravity (+ J2) shooting refinement
  const refined = refineInterceptShootingMci(
    pLm,
    v1Initial,
    csmFuture.posMciM,
    tofSec,
    moonPlane,
    j2,
    5
  );

  const deltaVMciMps = vecSub(refined.v1, vLm);
  const deltaVMagMps = vecNorm(deltaVMciMps);
  const predictedArrivalRelVelMciMps = vecSub(refined.endVelMci, csmFuture.velMciMps);
  const predictedBrakingDvMps = vecNorm(predictedArrivalRelVelMciMps);

  const targetBurnAttitudeMci = buildCislunarAttitude(
    deltaVMagMps > 1e-4 ? deltaVMciMps : vecSub(pCsm, pLm),
    moonPlane.basisZ
  );

  return {
    deltaVMciMps,
    deltaVMagMps,
    targetBurnAttitudeMci,
    estimatedBurnSec: estimateFiniteBurnDurationSec(deltaVMagMps, massKg),
    transferDurationSec: tofSec,
    transferAngleRad: safeTransferAngle,
    predictedInterceptPosMciM: refined.endPosMci,
    predictedMissDistanceM: refined.missDistanceM,
    predictedArrivalRelVelMciMps,
    predictedBrakingDvMps,
    shootingIterations: refined.iterations,
  };
}

/**
 * Compute a small real-RCS midcourse rendezvous trim (`MC-1` / `MC-2`, typically `0.5–3 m/s`)
 * during the TPI transfer coast to refine intercept miss distance to `< 30 m` at arrival.
 */
export function computeMidcourseRendezvousTrimMci(
  lmPosMci: Vec3,
  lmVelMci: Vec3,
  csmPosMci: Vec3,
  csmVelMci: Vec3,
  timeToInterceptSec: number,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  options?: { readonly vehicleMassKg?: number; readonly j2Gravity?: boolean }
): MidcourseRendezvousTrimMci {
  const pLm = sanitizeVec3(lmPosMci, [MOON_RADIUS + 95_000, 0, 0]);
  const vLm = sanitizeVec3(lmVelMci, ZERO_VEC3);
  const pCsm = sanitizeVec3(csmPosMci, [MOON_RADIUS + LM_ASCENT_SPEC.nominalCsmOrbitAltM, 0, 0]);
  const vCsm = sanitizeVec3(csmVelMci, ZERO_VEC3);
  const j2 = options?.j2Gravity ?? true;
  const massKg = options?.vehicleMassKg ?? LM_ASCENT_SPEC.dryMassKg + 300;
  const tof = clamp(finiteNonNeg(timeToInterceptSec), 30, 4_000);

  const csmFuture = stepMciOrbitalBody(pCsm, vCsm, tof, moonPlane, j2, ZERO_VEC3, 10.0);
  const orbitNormalHat = vecNormalize(vecCross(pCsm, vCsm), vecScale(moonPlane.basisZ, -1));
  const lambert = solveLambertUniversalMci(pLm, csmFuture.posMciM, tof, orbitNormalHat, MOON_MU);
  const v1Initial = lambert ? lambert.v1 : vLm;

  const refined = refineInterceptShootingMci(
    pLm,
    v1Initial,
    csmFuture.posMciM,
    tof,
    moonPlane,
    j2,
    4
  );

  let deltaVMciMps = vecSub(refined.v1, vLm);
  let deltaVMagMps = vecNorm(deltaVMciMps);
  // Guard against degenerate near-zero-angle geometries
  const maxTrimDv = 30.0;
  if (deltaVMagMps > maxTrimDv) {
    deltaVMciMps = vecScale(deltaVMciMps, maxTrimDv / deltaVMagMps);
    deltaVMagMps = maxTrimDv;
  }

  const targetBurnAttitudeMci = buildCislunarAttitude(
    deltaVMagMps > 1e-4 ? deltaVMciMps : vecSub(pCsm, pLm),
    moonPlane.basisZ
  );

  return {
    deltaVMciMps,
    deltaVMagMps,
    targetBurnAttitudeMci,
    estimatedBurnSec: estimateFiniteBurnDurationSec(deltaVMagMps, massKg),
    timeToInterceptSec: tof,
    predictedMissDistanceM: refined.missDistanceM,
  };
}

// ---------------------------------------------------------------------------
// 7. Terminal Phase Finalization (TPF) Braking & Final Docking Closure
// ---------------------------------------------------------------------------

/**
 * Compute smooth multi-gate **Terminal Phase Finalization (`TPF`)** braking and nose-to-nose
 * docking closure guidance (`200 m -> 30 m -> 0 m` at `< 0.15 m/s` closure) in `MOON_INERTIAL`.
 *
 * Nulls lateral line-of-sight drift while tracking the classic Apollo braking-gate closure
 * velocity profile for real finite-thrust LM RCS execution.
 */
export function computeTpfBrakingDeltaVMci(
  lmPosMci: Vec3,
  lmVelMci: Vec3,
  csmPosMci: Vec3,
  csmVelMci: Vec3,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): TpfBrakingPlanMci {
  const pLm = sanitizeVec3(lmPosMci, [MOON_RADIUS + 110_000, 0, 0]);
  const vLm = sanitizeVec3(lmVelMci, ZERO_VEC3);
  const pCsm = sanitizeVec3(csmPosMci, [MOON_RADIUS + 110_000, 0, 0]);
  const vCsm = sanitizeVec3(csmVelMci, ZERO_VEC3);

  const relPos = vecSub(pCsm, pLm);
  const rangeM = vecNorm(relPos);
  const vRel = vecSub(vLm, vCsm); // Eagle velocity relative to Columbia
  const relativeSpeedMps = vecNorm(vRel);

  if (rangeM <= LUNAR_DOCKING_MAX_RANGE_M && relativeSpeedMps <= LUNAR_DOCKING_MAX_SPEED_MPS) {
    return {
      deltaVMciMps: ZERO_VEC3,
      deltaVMagMps: 0,
      targetBurnAttitudeMci: buildCislunarAttitude(vCsm, moonPlane.basisZ),
      rangeM,
      relativeSpeedMps,
      currentClosureSpeedMps: 0,
      targetClosureSpeedMps: 0,
      lateralSpeedMps: 0,
      phaseRecommendation: "DOCKED",
    };
  }

  const uLos = vecNormalize(relPos, vecNormalize(vCsm, moonPlane.basisY));
  const currentClosureSpeedMps = vecDot(vRel, uLos);
  const vLat = vecAddScaled(vRel, uLos, -currentClosureSpeedMps);
  const lateralSpeedMps = vecNorm(vLat);

  // Smooth piecewise-continuous Apollo braking gate velocity schedule (continuous at 5, 30, 150, 500, 1500 m)
  let targetClosureSpeedMps: number;
  if (rangeM > 1_500) {
    targetClosureSpeedMps = clamp(Math.sqrt(64 + 2 * 0.04 * (rangeM - 1_500)), 8.0, 12.0);
  } else if (rangeM > 500) {
    targetClosureSpeedMps = 3.0 + ((rangeM - 500) / 1_000) * 5.0;
  } else if (rangeM > 150) {
    targetClosureSpeedMps = 1.2 + ((rangeM - 150) / 350) * 1.8;
  } else if (rangeM > 30) {
    targetClosureSpeedMps = 0.35 + ((rangeM - 30) / 120) * 0.85;
  } else if (rangeM > 5) {
    targetClosureSpeedMps = 0.1 + ((rangeM - 5) / 25) * 0.25;
  } else {
    targetClosureSpeedMps = 0.1;
  }

  const vRelDesired = vecScale(uLos, targetClosureSpeedMps);
  const deltaVMciMps = vecSub(vRelDesired, vRel);
  const deltaVMagMps = vecNorm(deltaVMciMps);

  const phaseRecommendation: TpfBrakingPlanMci["phaseRecommendation"] =
    rangeM <= 150 ? "LUNAR_DOCKING" : "TPF_BRAKING";

  const targetBurnAttitudeMci = buildCislunarAttitude(uLos, moonPlane.basisZ);

  return {
    deltaVMciMps,
    deltaVMagMps,
    targetBurnAttitudeMci,
    rangeM,
    relativeSpeedMps,
    currentClosureSpeedMps,
    targetClosureSpeedMps,
    lateralSpeedMps,
    phaseRecommendation,
  };
}

// ---------------------------------------------------------------------------
// 8. Standalone Calibrated Orbital Presets (CSI_BURN, TPI_RENDEZVOUS, LUNAR_DOCKING)
// ---------------------------------------------------------------------------

/** Construct a retrograde circular lunar orbit state at angle `lonRad` in `moonPlane`. */
function buildRetrogradeCircularOrbitMci(
  altM: number,
  lonRad: number,
  moonPlane: MoonOrbitPlane
): { readonly posMciM: Vec3; readonly velMciMps: Vec3; readonly attMci: Quat } {
  const r = MOON_RADIUS + altM;
  const j2Factor = 1 + 1.5 * MOON_J2 * (MOON_RADIUS / r) ** 2;
  const v = Math.sqrt((MOON_MU / r) * j2Factor);
  const cosL = Math.cos(lonRad);
  const sinL = Math.sin(lonRad);

  const uR: Vec3 = [
    cosL * moonPlane.basisX[0] + sinL * moonPlane.basisY[0],
    cosL * moonPlane.basisX[1] + sinL * moonPlane.basisY[1],
    cosL * moonPlane.basisX[2] + sinL * moonPlane.basisY[2],
  ];
  // Retrograde motion decreases longitude: uT = sin(lon)*bx - cos(lon)*by
  const uT: Vec3 = [
    sinL * moonPlane.basisX[0] - cosL * moonPlane.basisY[0],
    sinL * moonPlane.basisX[1] - cosL * moonPlane.basisY[1],
    sinL * moonPlane.basisX[2] - cosL * moonPlane.basisY[2],
  ];

  const posMciM = vecScale(uR, r);
  const velMciMps = vecScale(uT, v);
  const attMci = buildCislunarAttitude(velMciMps, moonPlane.basisZ);
  return { posMciM, velMciMps, attMci };
}

/**
 * Build calibrated, physically consistent lunar-orbit initial states in `moonPlane` for
 * standalone Stage 4 jump-in presets (`CSI_BURN`, `TPI_RENDEZVOUS`, `LUNAR_DOCKING`, as well
 * as surface-aligned companion CSM states for `ASCENT_FULL` and `ASCENT_LIFTOFF`).
 */
export function createAscentRendezvousPresetState(
  preset: AscentScenarioPreset,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): AscentRendezvousPresetBundle {
  const csmAltM = LM_ASCENT_SPEC.nominalCsmOrbitAltM; // 110 km circular retrograde
  const baseGetSec = LM_ASCENT_SPEC.apollo11AscentGetOffsetSec;

  switch (preset) {
    case "CSI_BURN": {
      // Eagle at apolune (~85 km) of its 16.7 x 85 km insertion orbit; Columbia ~16.5 deg ahead
      const rAp = MOON_RADIUS + 85_000;
      const rPe = MOON_RADIUS + 16_700;
      const a = 0.5 * (rAp + rPe);
      const vAp = Math.sqrt(MOON_MU * (2 / rAp - 1 / a));

      const lmLon = 0;
      const csmLon = -16.5 * DEG_TO_RAD; // Retrograde ahead = smaller longitude
      const lmPosMciM = vecScale(moonPlane.basisX, rAp);
      const lmVelMciMps = vecScale(moonPlane.basisY, -vAp);
      const lmAttMci = buildCislunarAttitude(lmVelMciMps, moonPlane.basisZ);
      const csm = buildRetrogradeCircularOrbitMci(csmAltM, csmLon, moonPlane);

      return {
        preset,
        missionTimeSec: 3_420,
        getSec: baseGetSec + 3_420,
        moonPlane,
        siteEpochLonRad: lmLon,
        lmPosMciM,
        lmVelMciMps,
        lmAttMci,
        csmPosMciM: csm.posMciM,
        csmVelMciMps: csm.velMciMps,
        csmAttMci: csm.attMci,
        lmApsPropKg: 140,
        lmRcsPropKg: 230,
      };
    }

    case "TPI_RENDEZVOUS": {
      // Eagle in 82.2 km coelliptic circular orbit (Δh = 27.8 km below 110 km Columbia),
      // with Columbia ~1.95 deg ahead (elevation ~24.0 deg, reaching 26.6 deg in ~2 min!)
      const coellipticAltM = csmAltM - LM_ASCENT_SPEC.coellipticDeltaAltM;
      const lm = buildRetrogradeCircularOrbitMci(coellipticAltM, 0, moonPlane);
      const csm = buildRetrogradeCircularOrbitMci(csmAltM, -1.95 * DEG_TO_RAD, moonPlane);

      return {
        preset,
        missionTimeSec: 9_600,
        getSec: baseGetSec + 9_600,
        moonPlane,
        siteEpochLonRad: 0,
        lmPosMciM: lm.posMciM,
        lmVelMciMps: lm.velMciMps,
        lmAttMci: lm.attMci,
        csmPosMciM: csm.posMciM,
        csmVelMciMps: csm.velMciMps,
        csmAttMci: csm.attMci,
        lmApsPropKg: 140,
        lmRcsPropKg: 205,
      };
    }

    case "LUNAR_DOCKING": {
      // Eagle 120 m aft/below Columbia in 110 km circular retrograde orbit, closing at ~0.9 m/s
      const csm = buildRetrogradeCircularOrbitMci(csmAltM, 0, moonPlane);
      const uR = vecNormalize(csm.posMciM, moonPlane.basisX);
      const uFwd = vecNormalize(csm.velMciMps, vecScale(moonPlane.basisY, -1));
      const offsetVec = vecAdd(vecScale(uFwd, -110), vecScale(uR, -45));
      const lmPosMciM = vecAdd(csm.posMciM, offsetVec);
      const uLos = vecNormalize(vecSub(csm.posMciM, lmPosMciM), uFwd);
      const lmVelMciMps = vecAddScaled(csm.velMciMps, uLos, 0.9);
      const lmAttMci = buildCislunarAttitude(uLos, moonPlane.basisZ);

      return {
        preset,
        missionTimeSec: 12_450,
        getSec: baseGetSec + 12_450,
        moonPlane,
        siteEpochLonRad: 0,
        lmPosMciM,
        lmVelMciMps,
        lmAttMci,
        csmPosMciM: csm.posMciM,
        csmVelMciMps: csm.velMciMps,
        csmAttMci: csm.attMci,
        lmApsPropKg: 140,
        lmRcsPropKg: 185,
      };
    }

    case "ASCENT_LIFTOFF":
    case "ASCENT_FULL":
    default: {
      // Surface-aligned CSM-107 Columbia positioned at optimal ~14.5 deg West lead angle at liftoff
      const leadDeg = preset === "ASCENT_LIFTOFF" ? 14.5 : 8.5;
      const csm = buildRetrogradeCircularOrbitMci(csmAltM, -leadDeg * DEG_TO_RAD, moonPlane);
      const siteBase = TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
      const terrainZ = getSurfaceEnuZ(siteBase[0], siteBase[1], true);
      const siteMci = tranquilityEnuToMoonInertial(
        [siteBase[0], siteBase[1], terrainZ - FOOTPAD_Z_BODY_M],
        ZERO_VEC3,
        IDENTITY_QUAT,
        0,
        moonPlane,
        0
      );

      return {
        preset,
        missionTimeSec: 0,
        getSec: baseGetSec - (preset === "ASCENT_LIFTOFF" ? 0 : 120),
        moonPlane,
        siteEpochLonRad: 0,
        lmPosMciM: siteMci.positionMciM,
        lmVelMciMps: siteMci.velocityMciMps,
        lmAttMci: siteMci.attitudeMci,
        csmPosMciM: csm.posMciM,
        csmVelMciMps: csm.velMciMps,
        csmAttMci: csm.attMci,
        lmApsPropKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
        lmRcsPropKg: 245,
      };
    }
  }
}
