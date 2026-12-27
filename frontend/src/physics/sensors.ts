/**
 * Closed-loop Apollo 11 LM-5 Inertial Measurement Unit (IMU: PIPA + CDU)
 * and 4-beam Landing Radar (LR: 1 altimeter range beam + 3 skewed velocity Doppler beams).
 *
 * Sensor Modeling Fidelity:
 * - **PIPA Accelerometers**: Integrate non-gravitational specific force in LM Body frame
 *   `(F_dps + F_rcs + F_contact) / m` into residual delta-V accumulators and emit signed
 *   integer pulses at `AGC_PIPA_PULSE_MPS = 0.0585 m/s` per pulse (for Block II `PINC`/`MINC`).
 * - **CDU Gimbal Angles**: Extract `[outerX, innerY, middleZ]` relative to the Apollo 11
 *   lunar landing REFSMMAT (aligned with the Westward approach orbital plane so pitchover
 *   uses the inner gimbal freely while out-of-plane yaw drives the middle gimbal), flagging
 *   `gimbalLockWarning` whenever `|middleZ| > 70 deg`.
 * - **4-Beam Landing Radar**: Two-position tilt antenna (`Pos 1` braking, `Pos 2` approach),
 *   raycasts all 4 beams against the curved Tranquility Base terrain field, checks realistic
 *   lock envelopes (`range < 15,000 m`, `incidence < 75 deg`), optionally injects deterministic
 *   Gaussian range/Doppler noise, and reconstructs 3D `velocityBodyMps` via exact 3x3 Doppler
 *   beam matrix inversion.
 */

import {
  AGC_PIPA_PULSE_MPS,
  DEG_TO_RAD,
  RADAR_MOUNT_BODY_M,
  ZERO_VEC3,
  type ImuState,
  type LandingRadarBeam,
  type LandingRadarState,
  type Mat3,
  type Quat,
  type Vec3,
} from "../contracts";
import { getLocalUpUnitEnu } from "./gravity";
import { raycastTerrain } from "./terrain";
import {
  clamp,
  invertMat3,
  mat3Mul,
  mat3MulVec,
  quatFromBasisEnu,
  quatRotateVec,
  quatToMat3,
  vecAdd,
  vecDot,
  vecSub,
} from "./vecMath";

// ---------------------------------------------------------------------------
// IMU (PIPA + CDU)
// ---------------------------------------------------------------------------

/** Middle Gimbal Angle (MGA) caution threshold triggering DSKY GIMBAL LOCK lamp (70 deg). */
export const IMU_GIMBAL_LOCK_WARNING_RAD = 70 * DEG_TO_RAD;

/**
 * Transpose of the Apollo 11 Lunar Landing REFSMMAT orientation in Local Tranquility Base ENU:
 *   `X_ref = -X_enu` (West along approach track)
 *   `Y_ref = -Y_enu` (South / Port when facing West)
 *   `Z_ref = +Z_enu` (Local Up)
 * This is a proper symmetric right-handed rotation (`det = +1`, 180 deg yaw about `+Z`).
 */
export const LUNAR_REFSMMAT_TRANSPOSE: Mat3 = [-1, 0, 0, 0, -1, 0, 0, 0, 1];

/**
 * Extract CDU gimbal angles `[outerX, innerY, middleZ]` (rad) from attitude `q` (body -> frame)
 * relative to a REFSMMAT using intrinsic `Y (inner) -> Z (middle) -> X (outer)`.
 * Defaults to `LUNAR_REFSMMAT_TRANSPOSE`.
 */
export function computeCduGimbalAngles(
  attitude: Quat,
  refsmmatTranspose: Mat3 = LUNAR_REFSMMAT_TRANSPOSE
): {
  gimbalAnglesRad: Vec3;
  gimbalLockWarning: boolean;
} {
  const rBodyToEnu = quatToMat3(attitude);
  const rRel = mat3Mul(refsmmatTranspose, rBodyToEnu);

  // R_rel = R_y(innerY) * R_z(middleZ) * R_x(outerX)
  // rRel[3] = sin(middleZ)
  const sinMiddle = clamp(rRel[3], -1, 1);
  const middleZ = Math.asin(sinMiddle);

  let outerX: number;
  let innerY: number;
  if (Math.abs(sinMiddle) >= 1 - 1e-10) {
    // At +-90 deg middle gimbal lock, fold roll into inner gimbal
    outerX = 0;
    innerY = Math.atan2(rRel[2], rRel[8]);
  } else {
    outerX = Math.atan2(-rRel[5], rRel[4]);
    innerY = Math.atan2(-rRel[6], rRel[0]);
  }

  return {
    gimbalAnglesRad: [outerX, innerY, middleZ],
    gimbalLockWarning: Math.abs(middleZ) > IMU_GIMBAL_LOCK_WARNING_RAD,
  };
}

/**
 * Reconstruct the Body -> Frame unit quaternion from REFSMMAT CDU gimbal angles
 * `[outerX, innerY, middleZ]` (rad) and the REFSMMAT rotation matrix `refsmmat` (REF -> Frame).
 * Inverse of `computeCduGimbalAngles` when `refsmmatTranspose = mat3Transpose(refsmmat)`.
 */
export function cduAnglesToQuat(angles: Vec3, refsmmat: Mat3 = LUNAR_REFSMMAT_TRANSPOSE): Quat {
  const [outerX, innerY, middleZ] = angles;
  const sx = Math.sin(outerX);
  const cx = Math.cos(outerX);
  const sy = Math.sin(innerY);
  const cy = Math.cos(innerY);
  const sz = Math.sin(middleZ);
  const cz = Math.cos(middleZ);

  // R_rel = R_y(innerY) * R_z(middleZ) * R_x(outerX)
  const rRel: Mat3 = [
    cy * cz,
    -cy * sz * cx + sy * sx,
    cy * sz * sx + sy * cx,
    sz,
    cz * cx,
    -cz * sx,
    -sy * cz,
    sy * sz * cx + cy * sx,
    -sy * sz * sx + cy * cx,
  ];
  const rBodyToFrame = mat3Mul(refsmmat, rRel);
  const bx: Vec3 = [rBodyToFrame[0], rBodyToFrame[3], rBodyToFrame[6]];
  const by: Vec3 = [rBodyToFrame[1], rBodyToFrame[4], rBodyToFrame[7]];
  const bz: Vec3 = [rBodyToFrame[2], rBodyToFrame[5], rBodyToFrame[8]];
  return quatFromBasisEnu(bx, by, bz);
}

/** Create initial zeroed IMU state for a given vehicle attitude and angular rate. */
export function createInitialImuState(
  attitude: Quat,
  omegaBodyRadPerSec: Vec3,
  refsmmatTranspose: Mat3 = LUNAR_REFSMMAT_TRANSPOSE
): ImuState {
  const { gimbalAnglesRad, gimbalLockWarning } = computeCduGimbalAngles(
    attitude,
    refsmmatTranspose
  );
  return {
    gimbalAnglesRad,
    gimbalLockWarning,
    sensedAccelBodyMps2: ZERO_VEC3,
    pipaVelocityAccumMps: ZERO_VEC3,
    pipaPulsesTotal: ZERO_VEC3,
    bodyRatesRadPerSec: omegaBodyRadPerSec,
  };
}

/**
 * Advance the closed-loop IMU by `dtSec`:
 * - Integrates non-gravitational specific force `specificForceBodyMps2` into PIPA accumulators.
 * - Quantizes signed integer pulses at `AGC_PIPA_PULSE_MPS` (`0.0585 m/s` per pulse).
 * - Updates CDU gimbal angles and gimbal-lock warning flag relative to `refsmmatTranspose`.
 */
export function stepImu(
  prev: ImuState,
  specificForceBodyMps2: Vec3,
  attitude: Quat,
  omegaBodyRadPerSec: Vec3,
  dtSec: number,
  refsmmatTranspose: Mat3 = LUNAR_REFSMMAT_TRANSPOSE
): { imu: ImuState; pipaDeltaPulses: Vec3 } {
  const dt = Math.max(dtSec, 0);

  const accX = prev.pipaVelocityAccumMps[0] + specificForceBodyMps2[0] * dt;
  const accY = prev.pipaVelocityAccumMps[1] + specificForceBodyMps2[1] * dt;
  const accZ = prev.pipaVelocityAccumMps[2] + specificForceBodyMps2[2] * dt;

  const px = Math.trunc(accX / AGC_PIPA_PULSE_MPS) || 0;
  const py = Math.trunc(accY / AGC_PIPA_PULSE_MPS) || 0;
  const pz = Math.trunc(accZ / AGC_PIPA_PULSE_MPS) || 0;

  const remX = accX - px * AGC_PIPA_PULSE_MPS;
  const remY = accY - py * AGC_PIPA_PULSE_MPS;
  const remZ = accZ - pz * AGC_PIPA_PULSE_MPS;

  const { gimbalAnglesRad, gimbalLockWarning } = computeCduGimbalAngles(
    attitude,
    refsmmatTranspose
  );

  const imu: ImuState = {
    gimbalAnglesRad,
    gimbalLockWarning,
    sensedAccelBodyMps2: specificForceBodyMps2,
    pipaVelocityAccumMps: [remX, remY, remZ],
    pipaPulsesTotal: [
      prev.pipaPulsesTotal[0] + px,
      prev.pipaPulsesTotal[1] + py,
      prev.pipaPulsesTotal[2] + pz,
    ],
    bodyRatesRadPerSec: omegaBodyRadPerSec,
  };

  return {
    imu,
    pipaDeltaPulses: [px, py, pz],
  };
}

// ---------------------------------------------------------------------------
// 4-Beam Landing Radar (LR)
// ---------------------------------------------------------------------------

/** Maximum valid Landing Radar slant range lock envelope (m). */
export const RADAR_MAX_RANGE_M = 15_000;

/** Minimum valid Landing Radar slant range lock envelope (m). */
export const RADAR_MIN_RANGE_M = 0.5;

/** Maximum beam incidence angle from surface normal for radar return lock (75 deg). */
export const RADAR_MAX_INCIDENCE_RAD = 75 * DEG_TO_RAD;

/**
 * Position 1 antenna tilt angle from body `-Z` toward `-X` for P63 braking phase (66 deg from `-Z`,
 * i.e. 24 deg off the aft `-X` axis — authentic LM Landing Radar braking position so beams point
 * nearly nadir when pitched ~70–80 deg retrograde during P63).
 */
const RADAR_POS1_TILT_RAD = 66 * DEG_TO_RAD;

/** Skew half-cone angle of the 3 Doppler velocity beams relative to boresight (22 deg). */
const DOPPLER_BEAM_SKEW_RAD = 22 * DEG_TO_RAD;

const SIN_SKEW = Math.sin(DOPPLER_BEAM_SKEW_RAD);
const COS_SKEW = Math.cos(DOPPLER_BEAM_SKEW_RAD);
const SQRT3_OVER_2 = Math.sqrt(3) * 0.5;

/** Nominal 4 beam unit vectors in antenna frame (boresight along `-Z`). */
const ANTENNA_BEAMS: readonly { id: number; kind: "range" | "velocity"; dir: Vec3 }[] = [
  { id: 0, kind: "range", dir: [0, 0, -1] },
  { id: 1, kind: "velocity", dir: [SIN_SKEW, 0, -COS_SKEW] },
  { id: 2, kind: "velocity", dir: [-0.5 * SIN_SKEW, SQRT3_OVER_2 * SIN_SKEW, -COS_SKEW] },
  { id: 3, kind: "velocity", dir: [-0.5 * SIN_SKEW, -SQRT3_OVER_2 * SIN_SKEW, -COS_SKEW] },
];

/** Deterministic Mulberry32 PRNG for repeatable radar range/Doppler noise. */
export class DeterministicNoiseRng {
  private state: number;

  constructor(seed = 0x19690720) {
    this.state = seed >>> 0;
  }

  /** Uniform random float in `(0, 1)`. */
  nextUniform(): number {
    this.state = (this.state + 0x6d2b79f5) | 0;
    let t = Math.imul(this.state ^ (this.state >>> 15), 1 | this.state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    const u = ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    return clamp(u, 1e-9, 1 - 1e-9);
  }

  /** Standard normal Gaussian sample `N(0, 1)` via Box-Muller transform. */
  nextGaussian(): number {
    const u1 = this.nextUniform();
    const u2 = this.nextUniform();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }
}

/** Rotate an antenna-frame beam vector into LM Body frame for antenna position `1` or `2`. */
export function getRadarBeamDirBody(antennaDir: Vec3, antennaPosition: 1 | 2): Vec3 {
  if (antennaPosition === 2) {
    return antennaDir;
  }
  // Rotate by +24 deg about body +Y so `-Z` tilts toward `-X` (`[-sin24, 0, -cos24]`)
  const c = Math.cos(RADAR_POS1_TILT_RAD);
  const s = Math.sin(RADAR_POS1_TILT_RAD);
  return [
    c * antennaDir[0] + s * antennaDir[2],
    antennaDir[1],
    -s * antennaDir[0] + c * antennaDir[2],
  ];
}

/**
 * Evaluate the 4-beam LM Landing Radar against the procedural Tranquility Base terrain.
 * Casts 1 altimeter range beam + 3 skewed velocity Doppler beams, checks lock envelopes,
 * applies optional deterministic noise, and reconstructs altitude and 3D body velocity.
 */
export function evaluateLandingRadar(
  posEnuM: Vec3,
  velEnuMps: Vec3,
  attitude: Quat,
  cgBodyM: Vec3,
  powered: boolean,
  antennaPosition: 1 | 2,
  radarNoiseEnabled: boolean,
  boulderFieldEnabled: boolean,
  rng: DeterministicNoiseRng
): LandingRadarState {
  if (!powered) {
    const offBeams: LandingRadarBeam[] = ANTENNA_BEAMS.map((b) => {
      const dirBody = getRadarBeamDirBody(b.dir, antennaPosition);
      return {
        id: b.id,
        kind: b.kind,
        directionEnu: quatRotateVec(attitude, dirBody),
        hitPointEnu: null,
        slantRangeM: null,
        dopplerVelMps: null,
        locked: false,
      };
    });
    return {
      powered: false,
      antennaPosition,
      rangeLock: false,
      velocityLock: false,
      altitudeM: null,
      slantRangeM: null,
      velocityBodyMps: null,
      beams: offBeams,
      dataGood: false,
      signalStrength: 0,
    };
  }

  // Radar antenna origin in ENU
  const mountArmBody = vecSub(RADAR_MOUNT_BODY_M, cgBodyM);
  const radarOriginEnu = vecAdd(posEnuM, quatRotateVec(attitude, mountArmBody));

  const beams: LandingRadarBeam[] = new Array<LandingRadarBeam>(4);
  const velBeamDirsBody: Vec3[] = [];
  const velBeamDopplers: number[] = [];

  let totalSignal = 0;
  let lockedCount = 0;

  for (let i = 0; i < 4; i++) {
    const spec = ANTENNA_BEAMS[i];
    const dirBody = getRadarBeamDirBody(spec.dir, antennaPosition);
    const dirEnu = quatRotateVec(attitude, dirBody);

    const hit = raycastTerrain(radarOriginEnu, dirEnu, RADAR_MAX_RANGE_M, boulderFieldEnabled);
    let locked =
      hit !== null &&
      hit.slantRangeM >= RADAR_MIN_RANGE_M &&
      hit.slantRangeM <= RADAR_MAX_RANGE_M &&
      hit.incidenceAngleRad < RADAR_MAX_INCIDENCE_RAD;

    let slantRangeM: number | null = null;
    let dopplerVelMps: number | null = null;
    let hitPointEnu: Vec3 | null = null;

    if (locked && hit !== null) {
      const rangeFactor = clamp(1 - hit.slantRangeM / (RADAR_MAX_RANGE_M * 1.15), 0.05, 1);
      const angleFactor = clamp(Math.cos(hit.incidenceAngleRad), 0, 1);
      const beamSignal = clamp(rangeFactor * angleFactor, 0, 1);

      // Stochastic dropout near extreme edge of lock envelope when noise is enabled
      if (radarNoiseEnabled && beamSignal < 0.14 && rng.nextUniform() > beamSignal * 7) {
        locked = false;
      } else {
        hitPointEnu = hit.hitPointEnu;
        const trueRange = hit.slantRangeM;
        const trueDoppler = vecDot(velEnuMps, dirEnu);

        if (radarNoiseEnabled) {
          const sigmaRange = 0.004 * trueRange + 0.15;
          const sigmaDoppler = 0.005 * Math.abs(trueDoppler) + 0.08;
          slantRangeM = Math.max(0.1, trueRange + rng.nextGaussian() * sigmaRange);
          dopplerVelMps = trueDoppler + rng.nextGaussian() * sigmaDoppler;
        } else {
          slantRangeM = trueRange;
          dopplerVelMps = trueDoppler;
        }

        totalSignal += beamSignal;
        lockedCount++;

        if (spec.kind === "velocity") {
          velBeamDirsBody.push(dirBody);
          velBeamDopplers.push(dopplerVelMps);
        }
      }
    }

    beams[i] = {
      id: spec.id,
      kind: spec.kind,
      directionEnu: dirEnu,
      hitPointEnu,
      slantRangeM,
      dopplerVelMps,
      locked,
    };
  }

  const rangeBeam = beams[0];
  const rangeLock = rangeBeam.locked && rangeBeam.slantRangeM !== null;
  let altitudeM: number | null = null;
  let slantRangeM: number | null = null;

  if (rangeLock && rangeBeam.slantRangeM !== null) {
    slantRangeM = rangeBeam.slantRangeM;
    const localUpEnu = getLocalUpUnitEnu(radarOriginEnu);
    const cosDown = clamp(-vecDot(rangeBeam.directionEnu, localUpEnu), 0, 1);
    altitudeM = Math.max(0, slantRangeM * cosDown);
  }

  // Reconstruct 3D LM body velocity from the 3 skewed Doppler beams via exact 3x3 inverse
  const velocityLock = velBeamDirsBody.length === 3;
  let velocityBodyMps: Vec3 | null = null;
  if (velocityLock) {
    const bMat: Mat3 = [
      velBeamDirsBody[0][0],
      velBeamDirsBody[0][1],
      velBeamDirsBody[0][2],
      velBeamDirsBody[1][0],
      velBeamDirsBody[1][1],
      velBeamDirsBody[1][2],
      velBeamDirsBody[2][0],
      velBeamDirsBody[2][1],
      velBeamDirsBody[2][2],
    ];
    const bInv = invertMat3(bMat);
    velocityBodyMps = mat3MulVec(bInv, [
      velBeamDopplers[0],
      velBeamDopplers[1],
      velBeamDopplers[2],
    ]);
  }

  const signalStrength = lockedCount > 0 ? clamp(totalSignal / 4, 0, 1) : 0;

  return {
    powered: true,
    antennaPosition,
    rangeLock,
    velocityLock,
    altitudeM,
    slantRangeM,
    velocityBodyMps,
    beams,
    dataGood: rangeLock && velocityLock,
    signalStrength,
  };
}
