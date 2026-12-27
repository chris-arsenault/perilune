/**
 * Five-mode Apollo 11 Observatory Camera Controller (pure TypeScript).
 *
 * Driven by a `CameraStageProfile` registry keyed by `MissionStageId`
 * (`POWERED_DESCENT`, `LAUNCH_TLI`, and extensible for cislunar/ascent/reentry),
 * computing exact float64 world-space eye/target coordinates, local up vectors,
 * surface floor clamping, and dynamically scaled `[near, far]` clip planes:
 *   - `CHASE_ORBIT`   : Smooth orbital chase around active spacecraft
 *   - `COCKPIT_LPD`   : Commander's window looking down LPD / downrange sightline
 *   - `SURFACE_TRACK` : Ground observer tracking the ascending/descending vehicle
 *   - `RADAR_BEAM`    : Oblique corridor / 4-beam Landing Radar framing
 *   - `FREE_ORBIT`    : Wide corridor/orbital overview of trajectory & curved horizon
 */

import {
  DEG_TO_RAD,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  MOON_RADIUS,
  TRANQUILITY_TERRAIN_META,
  type CameraMode,
  type CameraState,
  type MissionStageId,
  type ObservatorySnapshot,
  type Quat,
  type TerrainPatchMeta,
  type Vec3,
} from "../contracts";
import { isLaunchStageSnapshot } from "./dynamicOverlay";
import {
  KSC_GROUND_LEVEL_Z_M,
  earthCurvatureDropM,
  evaluateEarthLocalUpEnu,
} from "./geometry/kscPadGeometry";
import { LM_GEOMETRY_CONSTANTS } from "./geometry/lmGeometry";
import { SATURN_V_RENDER_CONSTANTS } from "./geometry/saturnVGeometry";
import { evaluatePlanetaryElevationM, evaluateTerrainElevationM } from "./geometry/terrainGeometry";
import {
  bodyPointToWorldEnu,
  clamp,
  lmStructuralOriginEnu,
  quatRotateVec3,
  vec3Add,
  vec3Cross,
  vec3Length,
  vec3Lerp,
  vec3Normalize,
  vec3Scale,
  vec3Sub,
  type Vec3Mut,
} from "./math";

/** Interactive orbit & FOV bounds for a single camera mode within a mission stage. */
export interface ModeOrbitParams {
  azimuthRad: number;
  elevationRad: number;
  distanceM: number;
  fovDeg: number;
  minDistM: number;
  maxDistM: number;
  minElRad: number;
  maxElRad: number;
}

/** Un-smoothed target camera pose returned by a `CameraStageProfile`. */
export interface CameraDesiredPose {
  readonly pos: Vec3Mut;
  readonly target: Vec3Mut;
  readonly up: Vec3Mut;
  readonly fovDeg: number;
  readonly floorClearanceM: number;
}

/**
 * Per-stage camera framing, local vertical, surface-floor clamp, and adaptive
 * near/far clip-plane policy keyed by `MissionStageId`.
 */
export interface CameraStageProfile {
  readonly stageId: MissionStageId;
  /** Primary celestial body mean radius (m) for horizon / cislunar far-plane scaling. */
  readonly bodyRadiusM: number;
  /** Create fresh per-mode initial orbit & FOV parameters for this stage. */
  createInitialModeParams(): Record<CameraMode, ModeOrbitParams>;
  /** Compute local radial "up" unit vector in this stage's ENU frame. */
  evaluateLocalUp(posEnuM: Vec3): Vec3Mut;
  /** Clamp a world-space eye position strictly above the planetary surface. */
  clampAboveSurface(posEnuM: Vec3Mut, clearanceM: number, terrainMeta: TerrainPatchMeta): Vec3Mut;
  /** Compute desired un-smoothed camera pose for the active mode and telemetry snapshot. */
  computeDesiredPose(
    mode: CameraMode,
    params: ModeOrbitParams,
    snapshot: ObservatorySnapshot | null,
    terrainMeta: TerrainPatchMeta
  ): CameraDesiredPose;
  /** Compute optimal perspective `[near, far]` clip planes (meters) for depth precision. */
  computeNearFar(mode: CameraMode, activeDistanceM: number): [number, number];
}

/** Compute an orbit offset around `localUp` in a body's local tangent frame. */
function computeLocalTangentOrbitOffset(
  azimuthRad: number,
  elevationRad: number,
  distanceM: number,
  localUp: Vec3
): Vec3Mut {
  const localEast = vec3Normalize(vec3Cross([0, 1, 0], localUp), [1, 0, 0]);
  const localNorth = vec3Cross(localUp, localEast);
  const cosEl = Math.cos(elevationRad);
  const eComp = Math.cos(azimuthRad) * cosEl * distanceM;
  const nComp = Math.sin(azimuthRad) * cosEl * distanceM;
  const uComp = Math.sin(elevationRad) * distanceM;
  return [
    localEast[0] * eComp + localNorth[0] * nComp + localUp[0] * uComp,
    localEast[1] * eComp + localNorth[1] * nComp + localUp[1] * uComp,
    localEast[2] * eComp + localNorth[2] * nComp + localUp[2] * uComp,
  ];
}

/** Compute a simple Cartesian ENU orbit offset around `+Z`. */
function computeEnuOrbitOffset(
  azimuthRad: number,
  elevationRad: number,
  distanceM: number
): Vec3Mut {
  const cosEl = Math.cos(elevationRad);
  return [
    Math.cos(azimuthRad) * cosEl * distanceM,
    Math.sin(azimuthRad) * cosEl * distanceM,
    Math.sin(elevationRad) * distanceM,
  ];
}

/** Clamp a world position strictly above Earth's spherical surface by `minClearanceM`. */
function clampAboveEarthSurface(posEnuM: Vec3Mut, minClearanceM: number): Vec3Mut {
  const rx = posEnuM[0];
  const ry = posEnuM[1];
  const rz = posEnuM[2] + EARTH_RADIUS;
  const r = Math.hypot(rx, ry, rz);
  const minR = EARTH_RADIUS + KSC_GROUND_LEVEL_Z_M + minClearanceM;
  if (r < minR && r > 1) {
    const scale = minR / r;
    return [rx * scale, ry * scale, rz * scale - EARTH_RADIUS];
  }
  return posEnuM;
}

/** Clamp a world position strictly above the analytical lunar planetary surface. */
function clampAboveLunarSurface(
  posEnuM: Vec3Mut,
  minClearanceM: number,
  terrainMeta: TerrainPatchMeta
): Vec3Mut {
  const floorZ = evaluatePlanetaryElevationM(posEnuM[0], posEnuM[1], terrainMeta) + minClearanceM;
  if (posEnuM[2] < floorZ) {
    return [posEnuM[0], posEnuM[1], floorZ];
  }
  return posEnuM;
}

/** Compute far clip plane scaled dynamically from `activeDistanceM` and body radius. */
function computeBodyScaledFarM(
  activeDistanceM: number,
  bodyRadiusM: number,
  bodyHorizonScale: number,
  minFarM: number
): number {
  return Math.max(minFarM, bodyRadiusM * bodyHorizonScale, activeDistanceM * 25);
}

/** Camera profile for Apollo 11 Powered Descent (`POWERED_DESCENT`, LM-5 Eagle). */
const POWERED_DESCENT_CAMERA_PROFILE: CameraStageProfile = {
  stageId: "POWERED_DESCENT",
  bodyRadiusM: MOON_RADIUS,

  createInitialModeParams(): Record<CameraMode, ModeOrbitParams> {
    return {
      CHASE_ORBIT: {
        azimuthRad: -0.72,
        elevationRad: 0.34,
        distanceM: 18.5,
        fovDeg: 46,
        minDistM: 4.5,
        maxDistM: 12_000,
        minElRad: -1.45,
        maxElRad: 1.48,
      },
      COCKPIT_LPD: {
        // Used as subtle Commander head-look yaw/pitch offsets inside the cabin
        azimuthRad: 0,
        elevationRad: 0,
        distanceM: 120,
        fovDeg: 58,
        minDistM: 20,
        maxDistM: 5000,
        minElRad: -0.45,
        maxElRad: 0.45,
      },
      SURFACE_TRACK: {
        // Observer offset azimuth & horizontal distance from actual Tranquility Base
        azimuthRad: -2.25,
        elevationRad: 0.08,
        distanceM: 34,
        fovDeg: 40,
        minDistM: 10,
        maxDistM: 450,
        minElRad: 0.02,
        maxElRad: 0.85,
      },
      RADAR_BEAM: {
        azimuthRad: -1.12,
        elevationRad: 0.24,
        distanceM: 1.0, // Multiplier over auto-framed LM-to-ground span
        fovDeg: 48,
        minDistM: 0.35,
        maxDistM: 4.0,
        minElRad: 0.04,
        maxElRad: 1.35,
      },
      FREE_ORBIT: {
        azimuthRad: -0.95,
        elevationRad: 0.44,
        distanceM: 380,
        fovDeg: 50,
        minDistM: 12,
        maxDistM: 260_000,
        minElRad: 0.05,
        maxElRad: 1.5,
      },
    };
  },

  evaluateLocalUp(): Vec3Mut {
    return [0, 0, 1];
  },

  clampAboveSurface(posEnuM, clearanceM, terrainMeta): Vec3Mut {
    return clampAboveLunarSurface(posEnuM, clearanceM, terrainMeta);
  },

  computeDesiredPose(mode, p, snapshot, terrainMeta): CameraDesiredPose {
    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 12];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;

    switch (mode) {
      case "CHASE_ORBIT": {
        const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const offset = computeEnuOrbitOffset(p.azimuthRad, p.elevationRad, p.distanceM);
        const pos = clampAboveLunarSurface(vec3Add(target, offset), 0.8, terrainMeta);
        return { pos, target, up: [0, 0, 1], fovDeg: p.fovDeg, floorClearanceM: 0.8 };
      }

      case "COCKPIT_LPD": {
        // Mounted at Commander's triangular port window in LM Body frame
        const eyeBody = LM_GEOMETRY_CONSTANTS.commanderEyeBodyM;
        const structOrigin = snapshot
          ? lmStructuralOriginEnu(vehiclePos, attitude, snapshot.vehicle.mass.cgBodyM)
          : vehiclePos;
        const pos = bodyPointToWorldEnu(eyeBody, structOrigin, attitude);

        // Look forward (+X) pitched down toward the active LPD elevation angle
        const lpdDeg = snapshot ? clamp(snapshot.klumpp.lpdAngleDeg, 10, 46) : 28;
        const lookDownRad = lpdDeg * DEG_TO_RAD - p.elevationRad;
        const lookYawRad = p.azimuthRad;

        const dirBody: Vec3 = [
          Math.cos(lookDownRad) * Math.cos(lookYawRad),
          Math.cos(lookDownRad) * Math.sin(lookYawRad),
          -Math.sin(lookDownRad),
        ];
        const dirEnu = vec3Normalize(quatRotateVec3(attitude, dirBody));
        const altM = snapshot ? Math.max(2, snapshot.vehicle.altitudeM) : 120;
        const downComponent = -dirEnu[2];
        const lpdSlantM =
          downComponent > 0.08
            ? clamp(altM / downComponent, 8, 120_000)
            : clamp(altM * 8, 40, 120_000);
        const target = vec3Add(pos, vec3Scale(dirEnu, lpdSlantM));
        const up = vec3Normalize(quatRotateVec3(attitude, [0, 0, 1]));
        return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
      }

      case "SURFACE_TRACK": {
        const site = terrainMeta.actualTranquilityBaseEnuM;
        const obsX = site[0] + Math.cos(p.azimuthRad) * p.distanceM;
        const obsY = site[1] + Math.sin(p.azimuthRad) * p.distanceM;
        const groundZ = evaluateTerrainElevationM(obsX, obsY, terrainMeta);
        const eyeHeight = 2.2 + Math.sin(p.elevationRad) * p.distanceM * 0.45;
        const pos: Vec3Mut = [obsX, obsY, groundZ + eyeHeight];
        const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];

        const slantDist = vec3Length(vec3Sub(target, pos));
        const teleT = clamp((slantDist - 40) / 1400, 0, 1);
        const fovDeg = clamp(44 - teleT * 18, 24, 48);
        return { pos, target, up: [0, 0, 1], fovDeg, floorClearanceM: 0 };
      }

      case "RADAR_BEAM": {
        let groundFocus: Vec3Mut = [
          vehiclePos[0],
          vehiclePos[1],
          evaluatePlanetaryElevationM(vehiclePos[0], vehiclePos[1], terrainMeta),
        ];

        if (snapshot) {
          let sx = 0;
          let sy = 0;
          let sz = 0;
          let hitCount = 0;
          for (const beam of snapshot.vehicle.radar.beams) {
            if (beam.locked && beam.hitPointEnu) {
              sx += beam.hitPointEnu[0];
              sy += beam.hitPointEnu[1];
              sz += beam.hitPointEnu[2];
              hitCount += 1;
            }
          }
          if (hitCount > 0) {
            groundFocus = [sx / hitCount, sy / hitCount, sz / hitCount];
          }
        }

        const target = vec3Lerp(vehiclePos, groundFocus, 0.36);
        const span = Math.max(12, vec3Length(vec3Sub(vehiclePos, groundFocus)));
        const autoDist = clamp(span * 1.35 * p.distanceM, 18, 6500);
        const offset = computeEnuOrbitOffset(p.azimuthRad, p.elevationRad, autoDist);
        const pos = clampAboveLunarSurface(vec3Add(target, offset), 1.5, terrainMeta);
        return { pos, target, up: [0, 0, 1], fovDeg: p.fovDeg, floorClearanceM: 1.5 };
      }

      case "FREE_ORBIT": {
        const site = terrainMeta.actualTranquilityBaseEnuM;
        const distToSite = vec3Length(vec3Sub(vehiclePos, site));
        const blendToSite = 0.35 * clamp((1600 - distToSite) / 600, 0, 1);
        const target = vec3Lerp(vehiclePos, site, blendToSite);
        const offset = computeEnuOrbitOffset(p.azimuthRad, p.elevationRad, p.distanceM);
        const pos = clampAboveLunarSurface(vec3Add(target, offset), 3.0, terrainMeta);
        return { pos, target, up: [0, 0, 1], fovDeg: p.fovDeg, floorClearanceM: 3.0 };
      }
    }
  },

  computeNearFar(mode, activeDistanceM): [number, number] {
    if (mode === "COCKPIT_LPD") {
      return [0.18, computeBodyScaledFarM(activeDistanceM, MOON_RADIUS, 0.26, 450_000)];
    }
    const near = clamp(activeDistanceM * 0.02, 0.35, 120);
    const far = computeBodyScaledFarM(activeDistanceM, MOON_RADIUS, 0.35, 600_000);
    return [near, far];
  },
};

/** Camera profile for Apollo 11 Saturn V Launch (`LAUNCH_TLI`, LC-39A -> 185 km Earth orbit). */
const LAUNCH_TLI_CAMERA_PROFILE: CameraStageProfile = {
  stageId: "LAUNCH_TLI",
  bodyRadiusM: EARTH_RADIUS,

  createInitialModeParams(): Record<CameraMode, ModeOrbitParams> {
    return {
      CHASE_ORBIT: {
        azimuthRad: -0.78,
        elevationRad: 0.22,
        distanceM: 165,
        fovDeg: 46,
        minDistM: 28,
        maxDistM: 450_000,
        minElRad: -1.42,
        maxElRad: 1.48,
      },
      COCKPIT_LPD: {
        // Subtle crew head-look offsets looking out the Apollo Command Module window
        azimuthRad: 0,
        elevationRad: 0,
        distanceM: 500,
        fovDeg: 58,
        minDistM: 50,
        maxDistM: 10_000,
        minElRad: -0.45,
        maxElRad: 0.45,
      },
      SURFACE_TRACK: {
        // Press / viewing stand ~340 m SW of LC-39A tracking the climbing Saturn V
        azimuthRad: -2.35,
        elevationRad: 0.04,
        distanceM: 340,
        fovDeg: 42,
        minDistM: 90,
        maxDistM: 2_500,
        minElRad: 0.01,
        maxElRad: 0.75,
      },
      RADAR_BEAM: {
        // Oblique ascent corridor framing Saturn V stack + plumes + Earth horizon
        azimuthRad: -1.08,
        elevationRad: 0.24,
        distanceM: 260,
        fovDeg: 48,
        minDistM: 45,
        maxDistM: 120_000,
        minElRad: -0.6,
        maxElRad: 1.35,
      },
      FREE_ORBIT: {
        // Wide orbital overview of LC-39A, Florida coastline, curved Earth & 185 km arc
        azimuthRad: -1.15,
        elevationRad: 0.36,
        distanceM: 1_800,
        fovDeg: 52,
        minDistM: 60,
        maxDistM: 2_200_000,
        minElRad: 0.04,
        maxElRad: 1.5,
      },
    };
  },

  evaluateLocalUp(posEnuM): Vec3Mut {
    return evaluateEarthLocalUpEnu(posEnuM);
  },

  clampAboveSurface(posEnuM, clearanceM): Vec3Mut {
    return clampAboveEarthSurface(posEnuM, clearanceM);
  },

  computeDesiredPose(mode, p, snapshot): CameraDesiredPose {
    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 42];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const localUp = evaluateEarthLocalUpEnu(vehiclePos);

    switch (mode) {
      case "CHASE_ORBIT": {
        const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const offset = computeLocalTangentOrbitOffset(
          p.azimuthRad,
          p.elevationRad,
          p.distanceM,
          localUp
        );
        const pos = clampAboveEarthSurface(vec3Add(target, offset), 3.0);
        return { pos, target, up: localUp, fovDeg: p.fovDeg, floorClearanceM: 3.0 };
      }

      case "COCKPIT_LPD": {
        // Apollo Command Module window looking outward/downrange
        const eyeBody = SATURN_V_RENDER_CONSTANTS.cmWindowEyeBodyM;
        const structOrigin: Vec3 = snapshot
          ? lmStructuralOriginEnu(vehiclePos, attitude, snapshot.vehicle.mass.cgBodyM)
          : [vehiclePos[0], vehiclePos[1], vehiclePos[2] - 42];
        const pos = bodyPointToWorldEnu(eyeBody, structOrigin, attitude);

        const basePitchRad = 0.58 + p.elevationRad;
        const lookYawRad = 0.16 + p.azimuthRad;
        const dirBody: Vec3 = [
          Math.cos(basePitchRad) * Math.cos(lookYawRad),
          Math.cos(basePitchRad) * Math.sin(lookYawRad),
          Math.sin(basePitchRad),
        ];
        const dirEnu = vec3Normalize(quatRotateVec3(attitude, dirBody));
        const target = vec3Add(pos, vec3Scale(dirEnu, 2_000));
        const up = vec3Normalize(quatRotateVec3(attitude, [0, 0, 1]));
        return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
      }

      case "SURFACE_TRACK": {
        // LC-39A press / viewing stand ~340 m away tracking the climbing Saturn V
        const obsX = Math.cos(p.azimuthRad) * p.distanceM;
        const obsY = Math.sin(p.azimuthRad) * p.distanceM;
        const groundZ = earthCurvatureDropM(obsX, obsY) + KSC_GROUND_LEVEL_Z_M;
        const eyeHeight = 6.0 + Math.sin(p.elevationRad) * p.distanceM * 0.35;
        const pos: Vec3Mut = [obsX, obsY, groundZ + eyeHeight];
        const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];

        const slantDist = vec3Length(vec3Sub(target, pos));
        const teleT = clamp((slantDist - 350) / 18_000, 0, 1);
        const fovDeg = clamp(44 - teleT * 26, 16, 46);
        return { pos, target, up: [0, 0, 1], fovDeg, floorClearanceM: 0 };
      }

      case "RADAR_BEAM": {
        const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const offset = computeLocalTangentOrbitOffset(
          p.azimuthRad,
          p.elevationRad,
          p.distanceM,
          localUp
        );
        const pos = clampAboveEarthSurface(vec3Add(target, offset), 4.0);
        return { pos, target, up: localUp, fovDeg: p.fovDeg, floorClearanceM: 4.0 };
      }

      case "FREE_ORBIT": {
        const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const offset = computeLocalTangentOrbitOffset(
          p.azimuthRad,
          p.elevationRad,
          p.distanceM,
          localUp
        );
        const pos = clampAboveEarthSurface(vec3Add(target, offset), 8.0);
        return { pos, target, up: localUp, fovDeg: p.fovDeg, floorClearanceM: 8.0 };
      }
    }
  },

  computeNearFar(mode, activeDistanceM): [number, number] {
    const far = computeBodyScaledFarM(activeDistanceM, EARTH_RADIUS, 0.72, 4_500_000);
    if (mode === "COCKPIT_LPD") {
      return [0.25, far];
    }
    if (mode === "SURFACE_TRACK") {
      return [2.0, far];
    }
    const near = clamp(activeDistanceM * 0.015, 1.0, 1_500);
    return [near, far];
  },
};

/** Registry of data-driven camera profiles keyed by `MissionStageId`. */
export const CAMERA_STAGE_PROFILES: Readonly<Partial<Record<MissionStageId, CameraStageProfile>>> =
  {
    POWERED_DESCENT: POWERED_DESCENT_CAMERA_PROFILE,
    LAUNCH_TLI: LAUNCH_TLI_CAMERA_PROFILE,
  };

/** Look up the `CameraStageProfile` for `stageId` (falling back to `POWERED_DESCENT`). */
export function getCameraStageProfile(stageId: MissionStageId): CameraStageProfile {
  return CAMERA_STAGE_PROFILES[stageId] ?? POWERED_DESCENT_CAMERA_PROFILE;
}

function resolveCameraStageId(snapshot: ObservatorySnapshot | null): MissionStageId {
  if (!snapshot) {
    return "POWERED_DESCENT";
  }
  if (isLaunchStageSnapshot(snapshot)) {
    return "LAUNCH_TLI";
  }
  return snapshot.stage?.id ?? "POWERED_DESCENT";
}

/**
 * Pure-TS camera controller computing exact float64 ENU camera state, up vector,
 * and adaptive depth clip planes across all 5 observatory modes and all mission stages.
 */
export class CameraController {
  private mode: CameraMode = "CHASE_ORBIT";
  private stageId: MissionStageId = "POWERED_DESCENT";
  private readonly modeParamsByStage = new Map<
    MissionStageId,
    Record<CameraMode, ModeOrbitParams>
  >();
  private terrainMeta: TerrainPatchMeta = TRANQUILITY_TERRAIN_META;

  private positionEnuM: Vec3Mut = [12, -12, 16];
  private targetEnuM: Vec3Mut = [0, 0, 8];
  private offsetEnuM: Vec3Mut = [12, -12, 8];
  private upEnu: Vec3Mut = [0, 0, 1];
  private activeDistanceM = 18.5;
  private activeFovDeg = 46;
  private hasInitializedPosition = false;

  private get activeProfile(): CameraStageProfile {
    return getCameraStageProfile(this.stageId);
  }

  private get activeParams(): Record<CameraMode, ModeOrbitParams> {
    let params = this.modeParamsByStage.get(this.stageId);
    if (!params) {
      params = this.activeProfile.createInitialModeParams();
      this.modeParamsByStage.set(this.stageId, params);
    }
    return params;
  }

  /** Update terrain metadata (used for Tranquility Base observer placement). */
  setTerrainMeta(meta: TerrainPatchMeta): void {
    this.terrainMeta = meta;
  }

  /** Switch active camera preset mode. */
  setMode(mode: CameraMode): void {
    if (this.mode === mode) {
      return;
    }
    this.mode = mode;
    // Snap cleanly on mode switch so cockpit / surface views never fly through terrain
    this.hasInitializedPosition = false;
  }

  getMode(): CameraMode {
    return this.mode;
  }

  /** Active mission stage ID driving camera profile selection. */
  getStageId(): MissionStageId {
    return this.stageId;
  }

  /** Interactive orbital drag (rad). */
  orbit(deltaAzimuthRad: number, deltaElevationRad: number): void {
    const p = this.activeParams[this.mode];
    if (this.mode === "COCKPIT_LPD") {
      p.azimuthRad = clamp(p.azimuthRad + deltaAzimuthRad, -0.65, 0.65);
      p.elevationRad = clamp(p.elevationRad + deltaElevationRad, p.minElRad, p.maxElRad);
      return;
    }
    p.azimuthRad += deltaAzimuthRad;
    // Wrap azimuth into [-pi, pi]
    if (p.azimuthRad > Math.PI) {
      p.azimuthRad -= Math.PI * 2;
    } else if (p.azimuthRad < -Math.PI) {
      p.azimuthRad += Math.PI * 2;
    }
    p.elevationRad = clamp(p.elevationRad + deltaElevationRad, p.minElRad, p.maxElRad);
  }

  /** Interactive zoom (`factor < 1` zooms in, `factor > 1` zooms out). */
  zoom(factor: number): void {
    if (!Number.isFinite(factor) || factor <= 0) {
      return;
    }
    const p = this.activeParams[this.mode];
    if (this.mode === "COCKPIT_LPD") {
      p.fovDeg = clamp(p.fovDeg * factor, 28, 78);
      return;
    }
    p.distanceM = clamp(p.distanceM * factor, p.minDistM, p.maxDistM);
  }

  /**
   * Recompute camera eye, target, up vector, and FOV for the latest telemetry
   * snapshot and frame delta time `dtSec`.
   */
  update(snapshot: ObservatorySnapshot | null, dtSec = 1 / 60): void {
    const nextStageId = resolveCameraStageId(snapshot);
    if (nextStageId !== this.stageId) {
      this.stageId = nextStageId;
      // Snap cleanly when switching between stages of wildly different vehicle scale
      this.hasInitializedPosition = false;
    }

    const profile = this.activeProfile;
    const params = this.activeParams[this.mode];
    const desired = profile.computeDesiredPose(this.mode, params, snapshot, this.terrainMeta);
    this.applySmoothing(desired, profile, dtSec);
  }

  /**
   * Shared exponential smoothing tail for exterior views and rigid snap for
   * cockpit / stage transitions, guaranteeing zero world-space target lag at
   * orbital velocities and strict surface-floor clearance.
   */
  private applySmoothing(
    desired: CameraDesiredPose,
    profile: CameraStageProfile,
    dtSec: number
  ): void {
    const desiredOffset = vec3Sub(desired.pos, desired.target);
    const shouldSnap = !this.hasInitializedPosition || this.mode === "COCKPIT_LPD";
    if (shouldSnap) {
      this.targetEnuM = desired.target;
      this.offsetEnuM = desiredOffset;
      this.positionEnuM = desired.pos;
      this.upEnu = desired.up;
      this.activeFovDeg = desired.fovDeg;
      this.hasInitializedPosition = true;
    } else {
      const safeDt = clamp(dtSec, 0.001, 0.1);
      const alpha = 1 - Math.exp(-10 * safeDt);
      this.targetEnuM = desired.target;
      if (this.mode === "SURFACE_TRACK") {
        // Stationary ground observer: damp observer position smoothly while locking look-at target
        this.positionEnuM = vec3Lerp(this.positionEnuM, desired.pos, alpha);
        this.offsetEnuM = vec3Sub(this.positionEnuM, this.targetEnuM);
      } else {
        // Vehicle-following modes: damp only the relative offset so vehicle stays dead-center
        this.offsetEnuM = vec3Lerp(this.offsetEnuM, desiredOffset, alpha);
        this.positionEnuM = profile.clampAboveSurface(
          vec3Add(this.targetEnuM, this.offsetEnuM),
          desired.floorClearanceM,
          this.terrainMeta
        );
      }
      this.upEnu = vec3Normalize(vec3Lerp(this.upEnu, desired.up, alpha));
      this.activeFovDeg = this.activeFovDeg + (desired.fovDeg - this.activeFovDeg) * alpha;
    }

    this.activeDistanceM = Math.max(0.1, vec3Length(vec3Sub(this.targetEnuM, this.positionEnuM)));
  }

  /** Current camera up vector in Local ENU frame. */
  getViewUpEnu(): Vec3 {
    return [this.upEnu[0], this.upEnu[1], this.upEnu[2]];
  }

  /**
   * Compute optimal perspective `[near, far]` clip planes (meters) for maximum
   * depth-buffer precision in the active stage & mode without clipping either
   * the vehicle window frame or distant planetary/cislunar horizons.
   */
  computeNearFar(): [number, number] {
    return this.activeProfile.computeNearFar(this.mode, this.activeDistanceM);
  }

  /** Return immutable `CameraState` snapshot matching `src/contracts/renderer.ts`. */
  getCameraState(): CameraState {
    const p = this.activeParams[this.mode];
    return {
      mode: this.mode,
      azimuthRad: p.azimuthRad,
      elevationRad: p.elevationRad,
      distanceM: this.activeDistanceM,
      fovDeg: this.activeFovDeg,
      targetEnuM: [this.targetEnuM[0], this.targetEnuM[1], this.targetEnuM[2]],
      positionEnuM: [this.positionEnuM[0], this.positionEnuM[1], this.positionEnuM[2]],
    };
  }
}
