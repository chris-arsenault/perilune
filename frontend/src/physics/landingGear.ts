/**
 * Apollo 11 Lunar Module (LM-5 Eagle) 4-leg landing gear contact probes,
 * crushable aluminum honeycomb struts, lunar regolith Coulomb friction,
 * and touchdown outcome classification.
 *
 * Leg Indexing (right-handed CCW around LM Body `+Z` Thrust Axis):
 * - Leg 1: FWD  (`+X`: `[+4.70,  0.00, -2.35]` m)
 * - Leg 2: PORT (`+Y`: `[ 0.00, +4.70, -2.35]` m)
 * - Leg 3: AFT  (`-X`: `[-4.70,  0.00, -2.35]` m)
 * - Leg 4: STBD (`-Y`: `[ 0.00, -4.70, -2.35]` m)
 *
 * Each leg carries a 1.70 m lunar surface contact probe below its footpad that
 * illuminates the blue CONTACT LIGHT before footpad touchdown.
 */

import {
  MOON_RADIUS,
  RAD_TO_DEG,
  type LandingLegId,
  type LandingLegState,
  type Quat,
  type TouchdownStatus,
  type Vec3,
} from "../contracts";
import { getLocalUpUnitEnu } from "./gravity";
import { getAltitudeAboveTerrain, sampleTerrainNormal } from "./terrain";
import {
  clamp,
  quatInvRotateVec,
  quatRotateVec,
  vecAdd,
  vecCross,
  vecDot,
  vecNorm,
  vecSub,
} from "./vecMath";

/** Radial distance from LM centerline to each deployed footpad center (m). */
export const FOOTPAD_RADIUS_M = 4.7;

/** Footpad bottom Z coordinate in LM structural body frame at zero compression (m). */
export const FOOTPAD_Z_BODY_M = -2.35;

/** Length of lunar surface contact probe hanging below each footpad (m). */
export const CONTACT_PROBE_LENGTH_M = 1.7;

/** Maximum primary honeycomb crushable strut compression stroke (m; ~32 in). */
export const MAX_STRUT_COMPRESSION_M = 0.81;

/** Touchdown classification thresholds (strictly SI + deg). */
export const TOUCHDOWN_THRESHOLDS = {
  NOMINAL_MAX_VERT_MPS: 3.0,
  NOMINAL_MAX_HORIZ_MPS: 1.2,
  NOMINAL_MAX_TILT_DEG: 12.0,
  HARD_MAX_VERT_MPS: 6.0,
  HARD_MAX_HORIZ_MPS: 2.5,
  HARD_MAX_TILT_DEG: 20.0,
  TIPOVER_CRASH_TILT_DEG: 35.0,
} as const;

interface LegBlueprint {
  readonly id: LandingLegId;
  readonly label: "FWD" | "PORT" | "AFT" | "STBD";
  readonly footpadBodyM: Vec3;
}

export const LANDING_LEG_BLUEPRINTS: readonly LegBlueprint[] = [
  { id: 1, label: "FWD", footpadBodyM: [FOOTPAD_RADIUS_M, 0, FOOTPAD_Z_BODY_M] },
  { id: 2, label: "PORT", footpadBodyM: [0, FOOTPAD_RADIUS_M, FOOTPAD_Z_BODY_M] },
  { id: 3, label: "AFT", footpadBodyM: [-FOOTPAD_RADIUS_M, 0, FOOTPAD_Z_BODY_M] },
  { id: 4, label: "STBD", footpadBodyM: [0, -FOOTPAD_RADIUS_M, FOOTPAD_Z_BODY_M] },
];

/** Persistent plastic crush and touchdown state carried across physics substeps. */
export interface TouchdownTracker {
  contactLight: boolean;
  status: TouchdownStatus;
  hasFootpadTouched: boolean;
  settledTimeSec: number;
  touchdownVerticalSpeedMps: number | null;
  touchdownHorizontalSpeedMps: number | null;
  touchdownTiltDeg: number | null;
  /** Permanent plastic honeycomb compression per leg `[L1, L2, L3, L4]` (m). */
  plasticCrushM: [number, number, number, number];
}

/** Result of evaluating all 4 landing gear struts & regolith contact forces. */
export interface LandingGearEvalResult {
  legs: LandingLegState[];
  /** Net ground contact force in Local ENU frame (N). */
  forceEnuN: Vec3;
  /** Net ground contact force in LM Body frame (N). */
  forceBodyN: Vec3;
  /** Net ground contact torque about instantaneous CG in LM Body frame (N*m). */
  torqueBodyNm: Vec3;
  anyProbeContact: boolean;
  anyFootpadContact: boolean;
  footpadContactCount: number;
  /** Maximum strut penetration depth across all 4 legs (m). */
  maxPenetrationM: number;
}

/** Create fresh airborne touchdown tracker. */
export function createInitialTouchdownTracker(): TouchdownTracker {
  return {
    contactLight: false,
    status: "IN_FLIGHT",
    hasFootpadTouched: false,
    settledTimeSec: 0,
    touchdownVerticalSpeedMps: null,
    touchdownHorizontalSpeedMps: null,
    touchdownTiltDeg: null,
    plasticCrushM: [0, 0, 0, 0],
  };
}

/** Create initial airborne landing leg telemetry states. */
export function createInitialLandingLegs(altitudeM: number): LandingLegState[] {
  const clearance = Math.max(0, altitudeM + FOOTPAD_Z_BODY_M);
  return LANDING_LEG_BLUEPRINTS.map((bp) => ({
    id: bp.id,
    label: bp.label,
    footpadBodyM: bp.footpadBodyM,
    probeContact: clearance <= CONTACT_PROBE_LENGTH_M,
    footpadContact: clearance <= 0,
    strutCompressionM: 0,
    normalForceN: 0,
    groundClearanceM: clearance,
  }));
}

// Honeycomb & lunar regolith contact stiffness/damping parameters
const ELASTIC_K_N_PER_M = 65_000;
const HONEYCOMB_YIELD_M = 0.05;
const HONEYCOMB_CRUSH_FORCE_N = 16_000;
const HONEYCOMB_HARDENING_N_PER_M = 36_000;
const BOTTOM_OUT_K_N_PER_M = 280_000;
const STRUT_DAMPING_N_S_PER_M = 18_500;
const REGOLITH_MU = 0.72;
const FRICTION_VEL_SMOOTH_MPS = 0.08;

/**
 * Evaluate 4-leg lunar contact probes, honeycomb crushable strut normal forces,
 * regolith Coulomb friction, and optional hull guard contact.
 * Pure force/torque evaluation (does not mutate `tracker` when `commitPlastic = false`,
 * making it safe for intermediate RK4 stages!).
 */
export function evaluateLandingGearForces(
  posEnuM: Vec3,
  velEnuMps: Vec3,
  attitude: Quat,
  omegaBodyRadPerSec: Vec3,
  cgBodyM: Vec3,
  boulderFieldEnabled: boolean,
  tracker: TouchdownTracker,
  commitPlastic = false
): LandingGearEvalResult {
  let fxEnu = 0;
  let fyEnu = 0;
  let fzEnu = 0;
  let txBody = 0;
  let tyBody = 0;
  let tzBody = 0;

  let anyProbeContact = false;
  let anyFootpadContact = false;
  let footpadContactCount = 0;
  let maxPenetrationM = 0;

  const legs: LandingLegState[] = new Array<LandingLegState>(4);

  for (let i = 0; i < 4; i++) {
    const bp = LANDING_LEG_BLUEPRINTS[i];
    const armBody = vecSub(bp.footpadBodyM, cgBodyM);
    const armEnu = quatRotateVec(attitude, armBody);
    const padPosEnu = vecAdd(posEnuM, armEnu);

    const groundClearanceM = getAltitudeAboveTerrain(padPosEnu, boulderFieldEnabled);

    // Probe tip sits 1.70 m below footpad along LM body -Z
    const probeTipBody: Vec3 = [
      bp.footpadBodyM[0],
      bp.footpadBodyM[1],
      bp.footpadBodyM[2] - CONTACT_PROBE_LENGTH_M,
    ];
    const probeTipEnu = vecAdd(posEnuM, quatRotateVec(attitude, vecSub(probeTipBody, cgBodyM)));
    const probeClearanceM = getAltitudeAboveTerrain(probeTipEnu, boulderFieldEnabled);

    const probeContact = probeClearanceM <= 0 || groundClearanceM <= CONTACT_PROBE_LENGTH_M;
    const footpadContact = groundClearanceM <= 0;

    if (probeContact) anyProbeContact = true;

    let normalForceN = 0;
    let strutCompressionM = tracker.plasticCrushM[i];

    if (footpadContact) {
      anyFootpadContact = true;
      footpadContactCount++;

      // Sample local curved terrain normal directly beneath this footpad
      const rx = padPosEnu[0];
      const ry = padPosEnu[1];
      const rz = padPosEnu[2] + MOON_RADIUS;
      const rPad = Math.hypot(rx, ry, rz);
      const proj = MOON_RADIUS / Math.max(rPad, 1);
      const normalEnu = sampleTerrainNormal(rx * proj, ry * proj, boulderFieldEnabled);

      // Perpendicular penetration into terrain tangent plane
      const pen = Math.max(0, -groundClearanceM * Math.max(normalEnu[2], 0.35));
      if (pen > maxPenetrationM) maxPenetrationM = pen;

      const plastic = tracker.plasticCrushM[i];
      strutCompressionM = clamp(Math.max(plastic, pen), 0, MAX_STRUT_COMPRESSION_M);

      // Footpad velocity in ENU: v_cg + R * (omega × r_arm)
      const rotVelEnu = quatRotateVec(attitude, vecCross(omegaBodyRadPerSec, armBody));
      const padVelEnu = vecAdd(velEnuMps, rotVelEnu);

      // Normal velocity (negative = compressing into ground)
      const vNormal = vecDot(padVelEnu, normalEnu);

      // Piecewise elastic -> crushable honeycomb plateau -> bottom-out spring force
      let fSpring = 0;
      if (pen <= HONEYCOMB_YIELD_M) {
        fSpring = ELASTIC_K_N_PER_M * pen;
      } else if (pen <= MAX_STRUT_COMPRESSION_M) {
        const crushStroke = pen - HONEYCOMB_YIELD_M;
        // Plastic crush resists strongly during active compression, softer during rebound
        const activeCrush = vNormal < 0 ? HONEYCOMB_CRUSH_FORCE_N : HONEYCOMB_CRUSH_FORCE_N * 0.35;
        fSpring =
          ELASTIC_K_N_PER_M * HONEYCOMB_YIELD_M +
          activeCrush +
          HONEYCOMB_HARDENING_N_PER_M * crushStroke;
      } else {
        const excess = pen - MAX_STRUT_COMPRESSION_M;
        const maxCrushF =
          ELASTIC_K_N_PER_M * HONEYCOMB_YIELD_M +
          HONEYCOMB_CRUSH_FORCE_N +
          HONEYCOMB_HARDENING_N_PER_M * (MAX_STRUT_COMPRESSION_M - HONEYCOMB_YIELD_M);
        fSpring = maxCrushF + BOTTOM_OUT_K_N_PER_M * excess;
      }

      // Viscous strut & regolith damping (unilateral: ground never pulls downward)
      normalForceN = Math.max(0, fSpring - STRUT_DAMPING_N_S_PER_M * vNormal);

      if (commitPlastic && pen > HONEYCOMB_YIELD_M) {
        const newPlastic = clamp(pen - HONEYCOMB_YIELD_M, 0, MAX_STRUT_COMPRESSION_M);
        if (newPlastic > tracker.plasticCrushM[i]) {
          tracker.plasticCrushM[i] = newPlastic;
        }
      }

      // Tangential velocity & regularized Coulomb friction on lunar regolith
      const vTang: Vec3 = [
        padVelEnu[0] - vNormal * normalEnu[0],
        padVelEnu[1] - vNormal * normalEnu[1],
        padVelEnu[2] - vNormal * normalEnu[2],
      ];
      const vTangMag = vecNorm(vTang);
      let fricX = 0;
      let fricY = 0;
      let fricZ = 0;
      if (vTangMag > 1e-6 && normalForceN > 0) {
        const fricMag = REGOLITH_MU * normalForceN * Math.tanh(vTangMag / FRICTION_VEL_SMOOTH_MPS);
        const scale = -fricMag / vTangMag;
        fricX = vTang[0] * scale;
        fricY = vTang[1] * scale;
        fricZ = vTang[2] * scale;
      }

      const padForceEnu: Vec3 = [
        normalForceN * normalEnu[0] + fricX,
        normalForceN * normalEnu[1] + fricY,
        normalForceN * normalEnu[2] + fricZ,
      ];

      fxEnu += padForceEnu[0];
      fyEnu += padForceEnu[1];
      fzEnu += padForceEnu[2];

      const padForceBody = quatInvRotateVec(attitude, padForceEnu);
      const padTorqueBody = vecCross(armBody, padForceBody);
      txBody += padTorqueBody[0];
      tyBody += padTorqueBody[1];
      tzBody += padTorqueBody[2];
    }

    legs[i] = {
      id: bp.id,
      label: bp.label,
      footpadBodyM: bp.footpadBodyM,
      probeContact,
      footpadContact,
      strutCompressionM,
      normalForceN,
      groundClearanceM,
    };
  }

  // Descent Stage belly & Ascent Stage roof collision guard (prevents sinking on severe crash/tip-over)
  const guardPointsBody: readonly Vec3[] = [
    [0, 0, -1.95], // DPS bell / bottom bulkhead
    [0, 0, 2.5], // Ascent Stage upper roof
  ];
  for (let g = 0; g < guardPointsBody.length; g++) {
    const armBody = vecSub(guardPointsBody[g], cgBodyM);
    const guardPosEnu = vecAdd(posEnuM, quatRotateVec(attitude, armBody));
    const clearance = getAltitudeAboveTerrain(guardPosEnu, boulderFieldEnabled);
    if (clearance < 0) {
      const normalEnu = getLocalUpUnitEnu(guardPosEnu);
      const pen = -clearance;
      const rotVelEnu = quatRotateVec(attitude, vecCross(omegaBodyRadPerSec, armBody));
      const vGuard = vecAdd(velEnuMps, rotVelEnu);
      const vN = vecDot(vGuard, normalEnu);
      const fN = Math.max(0, 180_000 * pen - 28_000 * vN);
      const guardForceEnu: Vec3 = [
        fN * normalEnu[0] - 0.8 * fN * Math.tanh(vGuard[0] / 0.1),
        fN * normalEnu[1] - 0.8 * fN * Math.tanh(vGuard[1] / 0.1),
        fN * normalEnu[2],
      ];
      fxEnu += guardForceEnu[0];
      fyEnu += guardForceEnu[1];
      fzEnu += guardForceEnu[2];
      const guardForceBody = quatInvRotateVec(attitude, guardForceEnu);
      const guardTorque = vecCross(armBody, guardForceBody);
      txBody += guardTorque[0];
      tyBody += guardTorque[1];
      tzBody += guardTorque[2];
    }
  }

  const forceEnuN: Vec3 = [fxEnu, fyEnu, fzEnu];
  const forceBodyN = quatInvRotateVec(attitude, forceEnuN);

  return {
    legs,
    forceEnuN,
    forceBodyN,
    torqueBodyNm: [txBody, tyBody, tzBody],
    anyProbeContact,
    anyFootpadContact,
    footpadContactCount,
    maxPenetrationM,
  };
}

/** Compute vehicle tilt angle (deg) between LM Body `+Z` axis and local lunar radial Up. */
export function computeVehicleTiltDeg(posEnuM: Vec3, attitude: Quat): number {
  const localUpEnu = getLocalUpUnitEnu(posEnuM);
  const bodyUpEnu = quatRotateVec(attitude, [0, 0, 1]);
  const cosTilt = clamp(vecDot(bodyUpEnu, localUpEnu), -1, 1);
  return Math.acos(cosTilt) * RAD_TO_DEG;
}

/**
 * Update touchdown state machine (`IN_FLIGHT` -> `CONTACT_LIGHT` -> `LANDED_NOMINAL` /
 * `LANDED_HARD` / `CRASHED`) from current contact evaluation and vehicle kinematics.
 */
export function updateTouchdownTracker(
  tracker: TouchdownTracker,
  gearEval: LandingGearEvalResult,
  posEnuM: Vec3,
  velEnuMps: Vec3,
  attitude: Quat,
  omegaBodyRadPerSec: Vec3,
  dtSec: number
): void {
  if (tracker.status === "CRASHED" || tracker.status === "ABORTED") {
    return;
  }

  const localUpEnu = getLocalUpUnitEnu(posEnuM);
  const verticalSpeedMps = vecDot(velEnuMps, localUpEnu);
  const horizVel: Vec3 = [
    velEnuMps[0] - verticalSpeedMps * localUpEnu[0],
    velEnuMps[1] - verticalSpeedMps * localUpEnu[1],
    velEnuMps[2] - verticalSpeedMps * localUpEnu[2],
  ];
  const horizontalSpeedMps = vecNorm(horizVel);
  const tiltDeg = computeVehicleTiltDeg(posEnuM, attitude);
  const omegaMag = vecNorm(omegaBodyRadPerSec);

  if (gearEval.anyProbeContact) {
    tracker.contactLight = true;
    if (tracker.status === "IN_FLIGHT") {
      tracker.status = "CONTACT_LIGHT";
    }
  }

  if (gearEval.anyFootpadContact) {
    // Record initial touchdown impact speeds on first footpad contact
    if (!tracker.hasFootpadTouched) {
      tracker.hasFootpadTouched = true;
      tracker.touchdownVerticalSpeedMps = verticalSpeedMps;
      tracker.touchdownHorizontalSpeedMps = horizontalSpeedMps;
      tracker.touchdownTiltDeg = tiltDeg;
    }

    const impactVert = Math.abs(tracker.touchdownVerticalSpeedMps ?? verticalSpeedMps);
    const impactHoriz = tracker.touchdownHorizontalSpeedMps ?? horizontalSpeedMps;

    // Immediate crash check on excessive impact velocity, bottom-out, or tip-over past 35 deg
    if (
      impactVert > TOUCHDOWN_THRESHOLDS.HARD_MAX_VERT_MPS ||
      impactHoriz > TOUCHDOWN_THRESHOLDS.HARD_MAX_HORIZ_MPS ||
      tiltDeg > TOUCHDOWN_THRESHOLDS.TIPOVER_CRASH_TILT_DEG
    ) {
      tracker.touchdownTiltDeg = tiltDeg;
      tracker.status = "CRASHED";
      return;
    }

    // Check if the LM has settled onto its landing gear
    const isSettling =
      gearEval.footpadContactCount >= 3 &&
      Math.abs(verticalSpeedMps) < 0.25 &&
      horizontalSpeedMps < 0.25 &&
      omegaMag < 0.08;

    if (isSettling) {
      tracker.settledTimeSec += Math.max(dtSec, 0);
      if (tracker.settledTimeSec >= 0.35) {
        tracker.touchdownTiltDeg = tiltDeg;
        if (
          impactVert <= TOUCHDOWN_THRESHOLDS.NOMINAL_MAX_VERT_MPS &&
          impactHoriz <= TOUCHDOWN_THRESHOLDS.NOMINAL_MAX_HORIZ_MPS &&
          tiltDeg <= TOUCHDOWN_THRESHOLDS.NOMINAL_MAX_TILT_DEG
        ) {
          tracker.status = "LANDED_NOMINAL";
        } else if (
          impactVert <= TOUCHDOWN_THRESHOLDS.HARD_MAX_VERT_MPS &&
          impactHoriz <= TOUCHDOWN_THRESHOLDS.HARD_MAX_HORIZ_MPS &&
          tiltDeg <= TOUCHDOWN_THRESHOLDS.HARD_MAX_TILT_DEG
        ) {
          tracker.status = "LANDED_HARD";
        } else {
          tracker.status = "CRASHED";
        }
      }
    } else {
      tracker.settledTimeSec = 0;
    }
  } else {
    tracker.settledTimeSec = 0;
  }
}
