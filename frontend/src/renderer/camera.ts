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
  EARTH_MOON_DISTANCE_M,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  MOON_RADIUS,
  TRANQUILITY_TERRAIN_META,
  type CameraMode,
  type CameraState,
  type MapFocusTarget,
  type MissionStageId,
  type ObservatorySnapshot,
  type Quat,
  type ReferenceFrameId,
  type TerrainPatchMeta,
  type Vec3,
  type ViewportSafeArea,
} from "../contracts";
import {
  isAscentStageSnapshot,
  isCislunarStageSnapshot,
  isLaunchStageSnapshot,
  isReentryStageSnapshot,
} from "./dynamicOverlay";
import { CM_REENTRY_GEOMETRY_CONSTANTS } from "./geometry/cmReentryGeometry";
import {
  CSM_GEOMETRY_CONSTANTS,
  isCsmCompanion,
  isLmCompanion,
  resolveCislunarLmStateInto,
  type MutableCislunarLmSeparationInfo,
} from "./geometry/csmGeometry";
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
  /** Multiplicative user zoom factor applied to bounding-sphere auto-framing in `CHASE_ORBIT` / `FREE_ORBIT` (default 1.0). */
  zoomFactor?: number;
  fovDeg: number;
  minDistM: number;
  maxDistM: number;
  minElRad: number;
  maxElRad: number;
}

/** Viewport aspect and HUD safe-area ratios used for automatic bounding-sphere camera framing. */
export interface CameraViewportMetrics {
  readonly aspect: number;
  readonly clearWidthRatio: number;
  readonly clearHeightRatio: number;
}

const DEFAULT_CAMERA_VIEWPORT: CameraViewportMetrics = {
  aspect: 16 / 9,
  clearWidthRatio: 0.56,
  clearHeightRatio: 0.84,
};

/** Un-smoothed target camera pose returned by a `CameraStageProfile`. */
export interface CameraDesiredPose {
  readonly pos: Vec3Mut;
  readonly target: Vec3Mut;
  readonly up: Vec3Mut;
  readonly fovDeg: number;
  readonly floorClearanceM: number;
  /** Smoothly damp look-at target (used in vehicle-relative inertial stages for high-warp <-> close-up transitions). */
  readonly smoothTarget?: boolean;
}

/**
 * Compute camera distance required to frame a vehicle of `boundingRadiusM`
 * cleanly inside `fillFraction` of the limiting unobstructed viewport axis.
 *
 * Automatically compensates for:
 * - Narrow / portrait aspect ratios (`aspect < 1`) where horizontal FOV shrinks
 * - Open desktop HUD docks (`clearWidthRatio < 1`, `clearHeightRatio < 1`)
 * - Vehicle / stack size transitions across mission stages & separations
 */
export function computeFramedDistanceM(
  boundingRadiusM: number,
  fovYDeg: number,
  aspect: number,
  fillFraction = 0.36,
  clearWidthRatio = 1,
  clearHeightRatio = 1
): number {
  const safeRadius = Math.max(0.5, Number.isFinite(boundingRadiusM) ? boundingRadiusM : 5);
  const safeFov = clamp(Number.isFinite(fovYDeg) ? fovYDeg : 46, 15, 110);
  const safeAspect = clamp(Number.isFinite(aspect) && aspect > 0 ? aspect : 16 / 9, 0.35, 4.0);
  const safeClearW = clamp(Number.isFinite(clearWidthRatio) ? clearWidthRatio : 1, 0.22, 1.0);
  const safeClearH = clamp(Number.isFinite(clearHeightRatio) ? clearHeightRatio : 1, 0.35, 1.0);
  const safeFill = clamp(Number.isFinite(fillFraction) ? fillFraction : 0.36, 0.15, 0.85);

  const tanHalfY = Math.tan(safeFov * 0.5 * DEG_TO_RAD);
  const effTanY = tanHalfY * safeClearH;
  const effTanX = tanHalfY * safeAspect * safeClearW;
  const limitingTan = Math.max(0.06, Math.min(effTanY, effTanX));
  return safeRadius / (limitingTan * safeFill);
}

/**
 * Per-stage camera framing, local vertical, surface-floor clamp, and adaptive
 * near/far clip-plane policy keyed by `MissionStageId`.
 */
export interface CameraStageProfile {
  readonly stageId: MissionStageId;
  /** Primary celestial body mean radius (m) for horizon / cislunar far-plane scaling. */
  readonly bodyRadiusM: number;
  /** Physical bounding radius (m) of the active spacecraft stack for automatic framing. */
  getVehicleBoundingRadiusM(snapshot: ObservatorySnapshot | null): number;
  /** Create fresh per-mode initial orbit & FOV parameters for this stage. */
  createInitialModeParams(): Record<CameraMode, ModeOrbitParams>;
  /** Compute local radial "up" unit vector in this stage's ENU frame. */
  evaluateLocalUp(posEnuM: Vec3): Vec3Mut;
  /** Clamp a world-space eye position strictly above the planetary surface. */
  clampAboveSurface(
    posEnuM: Vec3Mut,
    clearanceM: number,
    terrainMeta: TerrainPatchMeta,
    snapshot?: ObservatorySnapshot | null,
    mode?: CameraMode
  ): Vec3Mut;
  /** Compute desired un-smoothed camera pose for the active mode and telemetry snapshot. */
  computeDesiredPose(
    mode: CameraMode,
    params: ModeOrbitParams,
    snapshot: ObservatorySnapshot | null,
    terrainMeta: TerrainPatchMeta,
    framedChaseDistanceM?: number,
    viewport?: CameraViewportMetrics,
    mapFocus?: MapFocusTarget
  ): CameraDesiredPose;
  /** Compute optimal perspective `[near, far]` clip planes (meters) for depth precision. */
  computeNearFar(
    mode: CameraMode,
    activeDistanceM: number,
    snapshot?: ObservatorySnapshot | null
  ): [number, number];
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

/**
 * Clamp a **vehicle-relative** ECI camera eye position strictly outside both Earth (`[0,0,0]`)
 * and Moon (`moonPosEci`) spheres so no camera orbit or zoom can ever penetrate either planet.
 *
 * - In `FREE_ORBIT` (`MAP`), smoothly keeps camera outside `1.08 * EARTH_RADIUS` and
 *   `1.12 * MOON_RADIUS` (zero step jumps!).
 * - In Flight / Chase / Surface / Radar modes, keeps camera outside `EARTH_RADIUS + 20 km`
 *   and `MOON_RADIUS + 5 km` locally, ramping smoothly to `1.08 * R_E` / `1.12 * R_M` across
 *   `50 km -> 500 km` so no step pop ever occurs!
 */
function clampOutsideEarthAndMoonEci(
  posRel: Vec3Mut,
  extraClearanceM: number,
  snapshot?: ObservatorySnapshot | null,
  mode?: CameraMode
): Vec3Mut {
  const originEci: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [EARTH_RADIUS + 185_200, 0, 0];
  const moonPosEci: Vec3 = snapshot?.cislunar
    ? snapshot.cislunar.moonPositionEciM
    : [EARTH_MOON_DISTANCE_M, 0, 0];

  let cx = originEci[0] + posRel[0];
  let cy = originEci[1] + posRel[1];
  let cz = originEci[2] + posRel[2];

  const relDist = Math.hypot(posRel[0], posRel[1], posRel[2]);
  const extra = Math.max(0, extraClearanceM);
  const vehEarthDist = Math.hypot(originEci[0], originEci[1], originEci[2]);
  const vehMoonDist = Math.hypot(
    originEci[0] - moonPosEci[0],
    originEci[1] - moonPosEci[1],
    originEci[2] - moonPosEci[2]
  );

  const wideBlend = mode === "FREE_ORBIT" ? 1 : clamp((relDist - 50_000) / 450_000, 0, 1);
  const closeEarthSafeR = EARTH_RADIUS + 20_000;
  const earthSafeR = closeEarthSafeR + (EARTH_RADIUS * 1.08 - closeEarthSafeR) * wideBlend + extra;
  const earthDist = Math.hypot(cx, cy, cz);
  if (earthDist < earthSafeR) {
    if (earthDist > 1e-3) {
      const scale = earthSafeR / earthDist;
      cx *= scale;
      cy *= scale;
      cz *= scale;
    } else {
      const inv = vehEarthDist > 1 ? 1 / vehEarthDist : 0;
      const ux = inv > 0 ? originEci[0] * inv : 1;
      const uy = inv > 0 ? originEci[1] * inv : 0;
      const uz = inv > 0 ? originEci[2] * inv : 0;
      cx = ux * earthSafeR;
      cy = uy * earthSafeR;
      cz = uz * earthSafeR;
    }
  }

  const mx = cx - moonPosEci[0];
  const my = cy - moonPosEci[1];
  const mz = cz - moonPosEci[2];
  const closeMoonSafeR = MOON_RADIUS + 5_000;
  const moonSafeR = closeMoonSafeR + (MOON_RADIUS * 1.12 - closeMoonSafeR) * wideBlend + extra;
  const moonDist = Math.hypot(mx, my, mz);
  if (moonDist < moonSafeR) {
    if (moonDist > 1e-3) {
      const scale = moonSafeR / moonDist;
      cx = moonPosEci[0] + mx * scale;
      cy = moonPosEci[1] + my * scale;
      cz = moonPosEci[2] + mz * scale;
    } else {
      const dx = originEci[0] - moonPosEci[0];
      const dy = originEci[1] - moonPosEci[1];
      const dz = originEci[2] - moonPosEci[2];
      const inv = vehMoonDist > 1 ? 1 / vehMoonDist : 0;
      const ux = inv > 0 ? dx * inv : -1;
      const uy = inv > 0 ? dy * inv : 0;
      const uz = inv > 0 ? dz * inv : 0;
      cx = moonPosEci[0] + ux * moonSafeR;
      cy = moonPosEci[1] + uy * moonSafeR;
      cz = moonPosEci[2] + uz * moonSafeR;
    }
  }

  return [cx - originEci[0], cy - originEci[1], cz - originEci[2]];
}

const ECI_MAP_MAX_DIST_M = 3_500_000_000;

interface EciMapFocusConfig {
  readonly target: Vec3Mut;
  readonly defaultDistM: number;
  readonly minDistM: number;
  readonly maxDistM: number;
}

/**
 * Compute real-scale KSP Map / System View focus target, default framing distance,
 * and `[minDistM, maxDistM]` zoom bounds across all 4 `MapFocusTarget` selections:
 *   - `"SYSTEM"`: Earth–Moon midpoint (`[5,000 km .. 3,500,000 km]`)
 *   - `"EARTH"` : Earth center (`[8,500 km .. 3,500,000 km]`)
 *   - `"SHIP"`  : Spacecraft `[0, 0, 0]` (`[2,000 km .. 3,500,000 km]`)
 *   - `"MOON"`  : Moon center (`[2,800 km .. 3,500,000 km]`)
 */
function getEciMapFocusConfig(
  focus: MapFocusTarget,
  originEci: Vec3,
  moonPosEci: Vec3,
  fovDeg: number,
  vp: CameraViewportMetrics
): EciMapFocusConfig {
  const earthRel: Vec3Mut = [-originEci[0], -originEci[1], -originEci[2]];
  const moonRel: Vec3Mut = [
    moonPosEci[0] - originEci[0],
    moonPosEci[1] - originEci[1],
    moonPosEci[2] - originEci[2],
  ];

  switch (focus) {
    case "EARTH":
      return {
        target: earthRel,
        defaultDistM: computeFramedDistanceM(
          EARTH_RADIUS * 1.55,
          fovDeg,
          vp.aspect,
          0.34,
          vp.clearWidthRatio,
          vp.clearHeightRatio
        ),
        minDistM: 8_500_000,
        maxDistM: ECI_MAP_MAX_DIST_M,
      };
    case "SHIP": {
      const earthDist = vec3Length(originEci);
      const moonDist = vec3Length(vec3Sub(originEci, moonPosEci));
      const defaultDistM =
        earthDist < 25_000_000 ? 22_000_000 : moonDist < 25_000_000 ? 9_000_000 : 120_000_000;
      return {
        target: [0, 0, 0],
        defaultDistM,
        minDistM: 2_000_000,
        maxDistM: ECI_MAP_MAX_DIST_M,
      };
    }
    case "MOON":
      return {
        target: moonRel,
        defaultDistM: computeFramedDistanceM(
          MOON_RADIUS * 2.2,
          fovDeg,
          vp.aspect,
          0.32,
          vp.clearWidthRatio,
          vp.clearHeightRatio
        ),
        minDistM: 2_800_000,
        maxDistM: ECI_MAP_MAX_DIST_M,
      };
    case "SYSTEM":
    default:
      return {
        target: [
          0.5 * (earthRel[0] + moonRel[0]),
          0.5 * (earthRel[1] + moonRel[1]),
          0.5 * (earthRel[2] + moonRel[2]),
        ],
        defaultDistM: computeFramedDistanceM(
          0.56 * EARTH_MOON_DISTANCE_M,
          fovDeg,
          vp.aspect,
          0.44,
          vp.clearWidthRatio,
          vp.clearHeightRatio
        ),
        minDistM: 5_000_000,
        maxDistM: ECI_MAP_MAX_DIST_M,
      };
  }
}

/**
 * Compute a real-scale KSP **Map / System Overview** pose in vehicle-relative ECI
 * for any `MapFocusTarget` (`"SYSTEM" | "EARTH" | "SHIP" | "MOON"`).
 */
function computeEciMapPose(
  p: ModeOrbitParams,
  originEci: Vec3,
  moonPosEci: Vec3,
  snapshot: ObservatorySnapshot | null,
  vp: CameraViewportMetrics,
  focus: MapFocusTarget,
  azOffsetRad: number,
  elOffsetRad: number
): CameraDesiredPose {
  const cfg = getEciMapFocusConfig(focus, originEci, moonPosEci, p.fovDeg, vp);
  const baselineAz = Math.atan2(moonPosEci[1], moonPosEci[0]);
  const effDist = clamp(cfg.defaultDistM * (p.zoomFactor ?? 1), cfg.minDistM, cfg.maxDistM);
  const az = baselineAz - Math.PI * 0.5 + (p.azimuthRad + azOffsetRad);
  const el = clamp(p.elevationRad + elOffsetRad, p.minElRad, p.maxElRad);
  const offset = computeEnuOrbitOffset(az, el, effDist);
  const pos = clampOutsideEarthAndMoonEci(vec3Add(cfg.target, offset), 0, snapshot, "FREE_ORBIT");
  return {
    pos,
    target: cfg.target,
    up: [0, 0, 1],
    fovDeg: p.fovDeg,
    floorClearanceM: 0,
    smoothTarget: true,
  };
}

/**
 * Compute optimal `[near, far]` clip planes for deep-space ECI stages (`CISLUNAR_LOI` and
 * `TEI_REENTRY_SPLASHDOWN` in `EARTH_INERTIAL`):
 * - **Flight / Chase View** (`mode !== "FREE_ORBIT"`): tight local `[0.25 m, 250 km]`
 *   (`0.2 m` in cockpit) paired with the KSP Dual-Layer Scaled-Space Backdrop pass for
 *   real-scale Earth & Moon!
 * - **Map / System View** (`mode === "FREE_ORBIT"`): unified 100% real-scale depth pass
 *   with `near = clamp(activeDistanceM * 0.004, 1_000, 12_000_000)` and
 *   `far = Math.max(2_000_000_000, activeDistanceM * 25)` (`far / near ~ 2,000–6,000:1`
 *   at every zoom level from `2,000 km` to `3,500,000 km`).
 */
function computeCislunarNearFar(mode: CameraMode, activeDistanceM: number): [number, number] {
  if (mode === "FREE_ORBIT") {
    const near = clamp(activeDistanceM * 0.004, 1_000, 12_000_000);
    const far = Math.max(2_000_000_000, activeDistanceM * 25);
    return [near, far];
  }
  if (mode === "COCKPIT_LPD") {
    return [0.2, 250_000];
  }
  return [0.25, 250_000];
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

  getVehicleBoundingRadiusM(): number {
    // 9.4 m across landing footpads + RCS plume / probe clearance
    return 5.8;
  },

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

  computeDesiredPose(mode, p, snapshot, terrainMeta, framedChaseDistanceM): CameraDesiredPose {
    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 12];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;

    switch (mode) {
      case "CHASE_ORBIT": {
        const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const chaseDist = framedChaseDistanceM ?? p.distanceM;
        const offset = computeEnuOrbitOffset(p.azimuthRad, p.elevationRad, chaseDist);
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

  getVehicleBoundingRadiusM(snapshot): number {
    const stage = snapshot?.launch?.activeStage ?? 1;
    if (stage === 1) {
      // 110.6 m Saturn V + 120 m LC-39A Launch Umbilical Tower & F-1 plumes
      return 64;
    }
    if (stage === 2) {
      // S-II + S-IVB + CSM stack
      return 38;
    }
    // S-IVB + SLA + CSM orbital stack
    return 22;
  },

  createInitialModeParams(): Record<CameraMode, ModeOrbitParams> {
    return {
      CHASE_ORBIT: {
        azimuthRad: -0.78,
        elevationRad: 0.2,
        distanceM: 275,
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

  computeDesiredPose(mode, p, snapshot, _terrainMeta, framedChaseDistanceM): CameraDesiredPose {
    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 42];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const localUp = evaluateEarthLocalUpEnu(vehiclePos);

    switch (mode) {
      case "CHASE_ORBIT": {
        const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const chaseDist = framedChaseDistanceM ?? p.distanceM;
        const offset = computeLocalTangentOrbitOffset(
          p.azimuthRad,
          p.elevationRad,
          chaseDist,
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

/**
 * Camera profile for Apollo 11 TLI, TD&E Docking, Translunar Coast & LOI
 * (`CISLUNAR_LOI`, `EARTH_INERTIAL` 3-body frame).
 *
 * CRITICAL ZERO-JITTER INVARIANT:
 * All `positionEnuM` and `targetEnuM` coordinates emitted by this profile are
 * strictly **vehicle-relative** (vehicle CG sits at `[0, 0, 0]`) so that
 * `mat4LookAtCameraRelative` and downstream `CislunarScene` Float64 origin
 * shifting maintain sub-millimeter precision even at `384,400 km` from Earth!
 */
const CAMERA_CISLUNAR_LM_SCRATCH: MutableCislunarLmSeparationInfo = {
  isUndockedOrDoi: false,
  primaryIsLm: false,
  focusOnLm: false,
  lmGearDeployFrac: 0,
  syntheticSepM: 0,
};

const CISLUNAR_LOI_CAMERA_PROFILE: CameraStageProfile = {
  stageId: "CISLUNAR_LOI",
  bodyRadiusM: EARTH_RADIUS,

  getVehicleBoundingRadiusM(snapshot): number {
    const lmInfo = resolveCislunarLmStateInto(snapshot, CAMERA_CISLUNAR_LM_SCRATCH);
    if (snapshot?.phase === "DOI_BURN") {
      // Focused on undocked LM-5 Eagle (matches POWERED_DESCENT 5.8 m for zero-jump DOI -> PDI handoff!)
      return 5.8;
    }
    if (snapshot?.phase === "LM_UNDOCKING") {
      return lmInfo.primaryIsLm ? 7.5 : 13.5;
    }
    if (lmInfo.primaryIsLm) {
      return 5.8;
    }
    const cfg = snapshot?.cislunar?.stackConfig ?? "SIVB_STACK";
    if (cfg === "SIVB_STACK") {
      // Full 38.7 m S-IVB + SLA + CSM TLI stack
      return 22;
    }
    if (cfg === "CSM_FREE_TDE") {
      // Solo CSM + open S-IVB/LM docking corridor
      return 15;
    }
    // 18.5 m nose-to-nose CSM-107 + LM-5 Eagle docked stack
    return 10.5;
  },

  createInitialModeParams(): Record<CameraMode, ModeOrbitParams> {
    return {
      CHASE_ORBIT: {
        // Pure KSP Flight/Chase view locked strictly on the active spacecraft (6 m .. 2.5 km)
        azimuthRad: -0.78,
        elevationRad: 0.28,
        distanceM: 32,
        fovDeg: 46,
        minDistM: 6,
        maxDistM: 2_500,
        minElRad: -1.48,
        maxElRad: 1.48,
      },
      COCKPIT_LPD: {
        // Command Module forward rendezvous window looking along +Z docking probe
        azimuthRad: 0,
        elevationRad: 0,
        distanceM: 120,
        fovDeg: 58,
        minDistM: 10,
        maxDistM: 50_000,
        minElRad: -0.45,
        maxElRad: 0.45,
      },
      SURFACE_TRACK: {
        // Earth-Moon Corridor / Body-Anchored Track framing spacecraft against real-scale Earth/Moon
        azimuthRad: 0.34,
        elevationRad: 0.16,
        distanceM: 42,
        fovDeg: 44,
        minDistM: 6,
        maxDistM: 2_500,
        minElRad: -1.35,
        maxElRad: 1.35,
      },
      RADAR_BEAM: {
        // Burn / Docking Alignment View framing velocity/thrust axis & docking corridor
        azimuthRad: -0.58,
        elevationRad: 0.2,
        distanceM: 46,
        fovDeg: 48,
        minDistM: 6,
        maxDistM: 2_500,
        minElRad: -1.35,
        maxElRad: 1.35,
      },
      FREE_ORBIT: {
        // Real-Scale KSP Map / System View across SYSTEM / EARTH / SHIP / MOON focuses
        azimuthRad: 0,
        elevationRad: 0.62,
        distanceM: 1_200_000_000,
        zoomFactor: 1.0,
        fovDeg: 50,
        minDistM: 2_000_000,
        maxDistM: ECI_MAP_MAX_DIST_M,
        minElRad: -1.48,
        maxElRad: 1.48,
      },
    };
  },

  evaluateLocalUp(): Vec3Mut {
    return [0, 0, 1];
  },

  clampAboveSurface(posEnuM, clearanceM, _terrainMeta, snapshot, mode): Vec3Mut {
    return clampOutsideEarthAndMoonEci(posEnuM, clearanceM, snapshot, mode);
  },

  computeDesiredPose(
    mode,
    p,
    snapshot,
    _terrainMeta,
    framedChaseDistanceM,
    viewport,
    mapFocus
  ): CameraDesiredPose {
    const vp = viewport ?? DEFAULT_CAMERA_VIEWPORT;
    const att: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const cislunar = snapshot?.cislunar;
    const originEci: Vec3 = snapshot
      ? snapshot.vehicle.positionEnuM
      : [EARTH_RADIUS + 185_200, 0, 0];
    const moonPosEci: Vec3 = cislunar ? cislunar.moonPositionEciM : [EARTH_MOON_DISTANCE_M, 0, 0];
    const isMoonDom = cislunar?.dominantBody === "MOON";

    // Unit vector pointing from spacecraft toward the dominant celestial body (Earth or Moon)
    const toDominantBody = vec3Normalize(
      isMoonDom ? vec3Sub(moonPosEci, originEci) : [-originEci[0], -originEci[1], -originEci[2]],
      [-1, 0, 0]
    );
    const orbitalUp: Vec3Mut = [0, 0, 1];
    const lmInfo = resolveCislunarLmStateInto(snapshot, CAMERA_CISLUNAR_LM_SCRATCH);
    const cgRot = snapshot ? quatRotateVec3(att, snapshot.vehicle.mass.cgBodyM) : [0, 0, 0];
    const structOriginVehRel: Vec3 = [-cgRot[0], -cgRot[1], -cgRot[2]];

    // Focus target in vehicle-relative coordinates: [0,0,0] normally, or LM-5 Eagle during DOI_BURN
    // even when CSM-107 remains the primary vehicle in the snapshot!
    let focusTarget: Vec3Mut = [0, 0, 0];
    if (lmInfo.focusOnLm && !lmInfo.primaryIsLm && snapshot) {
      const comps = snapshot.companionBodies;
      let lmComp = undefined;
      if (comps) {
        for (let i = 0; i < comps.length; i++) {
          const comp = comps[i];
          if (!comp.docked && isLmCompanion(comp)) {
            lmComp = comp;
            break;
          }
        }
      }
      if (lmComp) {
        focusTarget = [
          lmComp.positionM[0] - originEci[0],
          lmComp.positionM[1] - originEci[1],
          lmComp.positionM[2] - originEci[2],
        ];
      } else if (lmInfo.syntheticSepM > 0) {
        const sepBody: Vec3 = [
          CSM_GEOMETRY_CONSTANTS.lmDockedOriginBodyM[0],
          CSM_GEOMETRY_CONSTANTS.lmDockedOriginBodyM[1],
          CSM_GEOMETRY_CONSTANTS.lmDockedOriginBodyM[2] + lmInfo.syntheticSepM,
        ];
        focusTarget = bodyPointToWorldEnu(sepBody, structOriginVehRel, att);
      }
    }

    switch (mode) {
      case "CHASE_ORBIT": {
        const target: Vec3Mut = [focusTarget[0], focusTarget[1], focusTarget[2]];
        const effDist = clamp(framedChaseDistanceM ?? p.distanceM, p.minDistM, p.maxDistM);
        // Reference azimuth against away-from-body direction so Earth/Moon sits cleanly in backdrop
        const bodyAz = Math.atan2(-toDominantBody[1], -toDominantBody[0]);
        const offset = computeEnuOrbitOffset(bodyAz + p.azimuthRad, p.elevationRad, effDist);
        const pos = clampOutsideEarthAndMoonEci(vec3Add(target, offset), 0, snapshot, mode);
        return {
          pos,
          target,
          up: orbitalUp,
          fovDeg: p.fovDeg,
          floorClearanceM: 0,
          smoothTarget: true,
        };
      }

      case "COCKPIT_LPD": {
        if (lmInfo.primaryIsLm) {
          // Mounted at LM Commander's triangular window looking forward (+X)
          const pos = bodyPointToWorldEnu(
            LM_GEOMETRY_CONSTANTS.commanderEyeBodyM,
            structOriginVehRel,
            att
          );
          const lookDirBody: Vec3 = vec3Normalize([
            Math.cos(p.elevationRad) * Math.cos(p.azimuthRad),
            Math.cos(p.elevationRad) * Math.sin(p.azimuthRad),
            Math.sin(p.elevationRad),
          ]);
          const dirEci = vec3Normalize(quatRotateVec3(att, lookDirBody), [1, 0, 0]);
          const target = vec3Add(pos, vec3Scale(dirEci, p.distanceM));
          const up = vec3Normalize(quatRotateVec3(att, [0, 0, 1]), [0, 0, 1]);
          return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
        }
        // Command Module forward rendezvous window looking along +Z docking probe
        const zShift =
          cislunar?.stackConfig === "SIVB_STACK" ? CSM_GEOMETRY_CONSTANTS.sivbStackCsmZOffsetM : 0;
        const eyeBody: Vec3 = [
          CSM_GEOMETRY_CONSTANTS.cmRendezvousEyeBodyM[0],
          CSM_GEOMETRY_CONSTANTS.cmRendezvousEyeBodyM[1],
          CSM_GEOMETRY_CONSTANTS.cmRendezvousEyeBodyM[2] + zShift,
        ];
        const pos = bodyPointToWorldEnu(eyeBody, structOriginVehRel, att);

        // Look forward (+Z) with subtle crew head-look offsets
        const lookDirBody: Vec3 = vec3Normalize([
          Math.sin(p.elevationRad),
          Math.sin(p.azimuthRad) * Math.cos(p.elevationRad),
          Math.cos(p.elevationRad) * Math.cos(p.azimuthRad),
        ]);
        const dirEci = vec3Normalize(quatRotateVec3(att, lookDirBody), [0, 0, 1]);
        const target = vec3Add(pos, vec3Scale(dirEci, p.distanceM));
        const up = vec3Normalize(quatRotateVec3(att, [1, 0, 0]), [0, 0, 1]);
        return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
      }

      case "SURFACE_TRACK": {
        // Earth-Moon Corridor / Body-Anchored Track: sit on the far side of the spacecraft looking
        // through the vehicle toward the glowing Earth (TLI) or Moon (SOI/LOI/DOI)!
        const target: Vec3Mut = [focusTarget[0], focusTarget[1], focusTarget[2]];
        const backAz = Math.atan2(-toDominantBody[1], -toDominantBody[0]);
        const offset = computeEnuOrbitOffset(backAz + p.azimuthRad, p.elevationRad, p.distanceM);
        const pos = clampOutsideEarthAndMoonEci(vec3Add(target, offset), 0, snapshot);
        return {
          pos,
          target,
          up: orbitalUp,
          fovDeg: p.fovDeg,
          floorClearanceM: 0,
          smoothTarget: true,
        };
      }

      case "RADAR_BEAM": {
        // Burn / Docking Alignment View: frame the thrust/velocity axis or TD&E docking corridor
        const isTde =
          !lmInfo.isUndockedOrDoi &&
          (snapshot?.phase === "TDE_DOCKING" ||
            (cislunar !== undefined &&
              !cislunar.lmDocked &&
              cislunar.stackConfig === "CSM_FREE_TDE"));

        let axisDir: Vec3Mut = vec3Normalize(quatRotateVec3(att, [0, 0, 1]), [1, 0, 0]);
        let target: Vec3Mut = [focusTarget[0], focusTarget[1], focusTarget[2]];

        if (isTde && snapshot?.companionBodies && snapshot.companionBodies.length > 0) {
          const comps = snapshot.companionBodies;
          let lmComp = comps[0];
          for (let i = 0; i < comps.length; i++) {
            if (comps[i].id === "lm-eagle-stowed") {
              lmComp = comps[i];
              break;
            }
          }
          const compVehRel: Vec3Mut = [
            lmComp.positionM[0] - originEci[0],
            lmComp.positionM[1] - originEci[1],
            lmComp.positionM[2] - originEci[2],
          ];
          target = vec3Scale(compVehRel, 0.45);
          axisDir = vec3Normalize(compVehRel, axisDir);
        } else if (snapshot) {
          const relVel =
            isMoonDom && cislunar
              ? vec3Sub(snapshot.vehicle.velocityEnuMps, cislunar.moonVelocityEciMps)
              : snapshot.vehicle.velocityEnuMps;
          if (vec3Length(relVel) > 1.0) {
            axisDir = vec3Normalize(relVel, axisDir);
          }
        }

        const baseAz = Math.atan2(-axisDir[1], -axisDir[0]);
        const offset = computeEnuOrbitOffset(baseAz + p.azimuthRad, p.elevationRad, p.distanceM);
        const pos = clampOutsideEarthAndMoonEci(vec3Add(target, offset), 0, snapshot);
        return {
          pos,
          target,
          up: orbitalUp,
          fovDeg: p.fovDeg,
          floorClearanceM: 0,
          smoothTarget: true,
        };
      }

      case "FREE_ORBIT": {
        // Real-Scale KSP Map / System View across SYSTEM / EARTH / SHIP / MOON focuses
        return computeEciMapPose(
          p,
          originEci,
          moonPosEci,
          snapshot,
          vp,
          mapFocus ?? "SYSTEM",
          0,
          0
        );
      }
    }
  },

  computeNearFar(mode, activeDistanceM, snapshot): [number, number] {
    const phase = snapshot?.phase;
    const isRecoveryEnu =
      snapshot?.stage?.frame?.id === "EARTH_RECOVERY_ENU" ||
      (snapshot?.stage?.frame?.id !== "EARTH_INERTIAL" &&
        (phase === "ENTRY_INTERFACE" ||
          phase === "ENTRY_PLASMA" ||
          phase === "DROGUE_DEPLOY" ||
          phase === "MAIN_CHUTES" ||
          phase === "SPLASHDOWN"));
    if (isRecoveryEnu) {
      const far = computeBodyScaledFarM(activeDistanceM, EARTH_RADIUS, 0.72, 4_500_000);
      if (mode === "COCKPIT_LPD") {
        return [0.2, far];
      }
      const near = clamp(activeDistanceM * 0.015, 0.25, 1_500);
      return [near, far];
    }
    return computeCislunarNearFar(mode, activeDistanceM);
  },
};

/**
 * Camera profile for Apollo 11 Stage 4: Lunar Ascent & Rendezvous
 * (`LUNAR_ASCENT_RENDEZVOUS`), spanning BOTH:
 * - `MOON_TRANQUILITY_ENU` (`SURFACE_STAY`, `ASCENT_BURN`): world ENU coordinates
 *   identical to `POWERED_DESCENT` for zero-jump P68 -> Surface Stay -> Liftoff continuity.
 * - `MOON_INERTIAL` (`ASCENT_ORBIT` through `DOCKED_LUNAR_ORBIT`): vehicle-relative
 *   coordinates (`vehicle CG = [0, 0, 0]`) for zero Float32 jitter at 1,850 km selenocentric radius.
 */
const LUNAR_ASCENT_CAMERA_PROFILE: CameraStageProfile = {
  stageId: "LUNAR_ASCENT_RENDEZVOUS",
  bodyRadiusM: MOON_RADIUS,

  getVehicleBoundingRadiusM(snapshot): number {
    if (!snapshot) {
      return 5.8;
    }
    const ascent = snapshot.ascent;
    const isStaged = ascent
      ? ascent.staged
      : snapshot.stage.frame.id === "MOON_INERTIAL" || snapshot.phase !== "SURFACE_STAY";
    if (!isStaged || snapshot.phase === "SURFACE_STAY") {
      // Complete LM-5 Eagle resting on Tranquility Base (matches POWERED_DESCENT 5.8 m)
      return 5.8;
    }
    const isDocked = Boolean(ascent?.docked) || snapshot.phase === "DOCKED_LUNAR_ORBIT";
    if (isDocked) {
      // Combined mated Ascent Stage + CSM-107 Columbia stack
      return 10.5;
    }
    if (snapshot.phase === "LUNAR_DOCKING" || snapshot.phase === "TPF_BRAKING") {
      // Smoothly ramp framing envelope across the 150 m TPF -> LUNAR_DOCKING entry (<= 160 m)
      // so both Eagle & Columbia stay framed with zero jump from 160 m -> 18 m -> 10.5 m hard dock
      const rangeM = ascent?.csmRangeM;
      if (rangeM !== undefined && Number.isFinite(rangeM) && rangeM <= 160) {
        const entryT = clamp((160 - rangeM) / 40, 0, 1);
        const dockR = rangeM > 18 ? clamp(10.5 + (rangeM - 18) * 0.25, 10.5, 36) : 10.5;
        return 3.8 + (dockR - 3.8) * entryT;
      }
      if (snapshot.phase === "LUNAR_DOCKING") {
        return 10.5;
      }
    }
    // Standalone LM-5 Eagle Ascent Stage (ASCENT_BURN, ASCENT_ORBIT, CSI, CDH, TPI, TPF)
    return 3.8;
  },

  createInitialModeParams(): Record<CameraMode, ModeOrbitParams> {
    return {
      CHASE_ORBIT: {
        azimuthRad: -0.72,
        elevationRad: 0.32,
        distanceM: 18.5,
        fovDeg: 46,
        minDistM: 4.0,
        maxDistM: 25_000_000,
        minElRad: -1.46,
        maxElRad: 1.48,
      },
      COCKPIT_LPD: {
        // Overhead rendezvous window looking along +Z toward Columbia / docking drogue
        azimuthRad: 0,
        elevationRad: 0,
        distanceM: 140,
        fovDeg: 58,
        minDistM: 10,
        maxDistM: 50_000,
        minElRad: -0.45,
        maxElRad: 0.45,
      },
      SURFACE_TRACK: {
        // Tranquility Base ground observer in ENU, or Moon-anchored orbital tracker in MCI
        azimuthRad: -2.25,
        elevationRad: 0.1,
        distanceM: 34,
        fovDeg: 42,
        minDistM: 10,
        maxDistM: 25_000_000,
        minElRad: -1.35,
        maxElRad: 1.35,
      },
      RADAR_BEAM: {
        // Rendezvous Radar RF beam / docking corridor view (multiplier over auto-framed span)
        azimuthRad: -0.92,
        elevationRad: 0.22,
        distanceM: 1.0,
        fovDeg: 48,
        minDistM: 0.35,
        maxDistM: 8.0,
        minElRad: -1.35,
        maxElRad: 1.35,
      },
      FREE_ORBIT: {
        // Wide lunar ascent & orbital overview showing both Eagle and Columbia
        azimuthRad: -0.95,
        elevationRad: 0.44,
        distanceM: 420,
        fovDeg: 50,
        minDistM: 12,
        maxDistM: 25_000_000,
        minElRad: -1.48,
        maxElRad: 1.48,
      },
    };
  },

  evaluateLocalUp(): Vec3Mut {
    return [0, 0, 1];
  },

  clampAboveSurface(posEnuM, clearanceM, terrainMeta): Vec3Mut {
    if (clearanceM <= 0) {
      return posEnuM;
    }
    return clampAboveLunarSurface(posEnuM, clearanceM, terrainMeta);
  },

  computeDesiredPose(mode, p, snapshot, terrainMeta, framedChaseDistanceM): CameraDesiredPose {
    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 5];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const ascent = snapshot?.ascent;
    const isInertial = snapshot?.stage.frame.id === "MOON_INERTIAL";
    const isStaged = ascent
      ? ascent.staged
      : isInertial || (snapshot !== null && snapshot.phase !== "SURFACE_STAY");
    const isDocked = Boolean(ascent?.docked) || snapshot?.phase === "DOCKED_LUNAR_ORBIT";

    // Locate CSM-107 Columbia companion body (if present)
    let csmComp = undefined;
    const comps = snapshot?.companionBodies;
    if (comps && comps.length > 0) {
      for (let i = 0; i < comps.length; i++) {
        if (isCsmCompanion(comps[i])) {
          csmComp = comps[i];
          break;
        }
      }
    }

    // -------------------------------------------------------------------------
    // FRAME A: MOON_TRANQUILITY_ENU (SURFACE_STAY & ASCENT_BURN)
    // -------------------------------------------------------------------------
    if (!isInertial) {
      switch (mode) {
        case "CHASE_ORBIT": {
          const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
          const chaseDist = clamp(framedChaseDistanceM ?? p.distanceM, p.minDistM, p.maxDistM);
          const offset = computeEnuOrbitOffset(p.azimuthRad, p.elevationRad, chaseDist);
          const pos = clampAboveLunarSurface(vec3Add(target, offset), 0.8, terrainMeta);
          return { pos, target, up: [0, 0, 1], fovDeg: p.fovDeg, floorClearanceM: 0.8 };
        }

        case "COCKPIT_LPD": {
          const structOrigin = snapshot
            ? lmStructuralOriginEnu(vehiclePos, attitude, snapshot.vehicle.mass.cgBodyM)
            : vehiclePos;
          if (!isStaged) {
            // Surface Stay: Commander's forward triangular window looking across Tranquility Base
            const pos = bodyPointToWorldEnu(
              LM_GEOMETRY_CONSTANTS.commanderEyeBodyM,
              structOrigin,
              attitude
            );
            const lookPitch = -0.18 + p.elevationRad;
            const dirBody: Vec3 = [
              Math.cos(lookPitch) * Math.cos(p.azimuthRad),
              Math.cos(lookPitch) * Math.sin(p.azimuthRad),
              Math.sin(lookPitch),
            ];
            const dirEnu = vec3Normalize(quatRotateVec3(attitude, dirBody), [1, 0, 0]);
            const target = vec3Add(pos, vec3Scale(dirEnu, p.distanceM));
            const up = vec3Normalize(quatRotateVec3(attitude, [0, 0, 1]), [0, 0, 1]);
            return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
          }
          // Ascent Burn: Overhead rendezvous window looking +Z toward lunar sky / Columbia
          const pos = bodyPointToWorldEnu(
            LM_GEOMETRY_CONSTANTS.rendezvousWindowEyeBodyM,
            structOrigin,
            attitude
          );
          const dirBody: Vec3 = vec3Normalize([
            Math.sin(p.elevationRad),
            Math.sin(p.azimuthRad) * Math.cos(p.elevationRad),
            Math.cos(p.elevationRad) * Math.cos(p.azimuthRad),
          ]);
          const dirEnu = vec3Normalize(quatRotateVec3(attitude, dirBody), [0, 0, 1]);
          const target = vec3Add(pos, vec3Scale(dirEnu, p.distanceM));
          const up = vec3Normalize(quatRotateVec3(attitude, [-1, 0, 0]), [0, 0, 1]);
          return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
        }

        case "SURFACE_TRACK": {
          // Tranquility Base ground observer watching Eagle blast off the Descent Stage
          const site = ascent?.descentStagePosEnuM ?? terrainMeta.actualTranquilityBaseEnuM;
          const dist = clamp(p.distanceM, 10, 450);
          const obsX = site[0] + Math.cos(p.azimuthRad) * dist;
          const obsY = site[1] + Math.sin(p.azimuthRad) * dist;
          const groundZ = evaluateTerrainElevationM(obsX, obsY, terrainMeta);
          const eyeHeight = 2.2 + Math.sin(clamp(p.elevationRad, 0.02, 0.85)) * dist * 0.45;
          const pos: Vec3Mut = [obsX, obsY, groundZ + eyeHeight];
          const target: Vec3Mut = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
          const slantDist = vec3Length(vec3Sub(target, pos));
          const teleT = clamp((slantDist - 40) / 1400, 0, 1);
          const fovDeg = clamp(44 - teleT * 18, 24, 48);
          return { pos, target, up: [0, 0, 1], fovDeg, floorClearanceM: 0 };
        }

        case "RADAR_BEAM": {
          // Frame Eagle + left-behind Descent Stage during liftoff, transitioning to ascent corridor
          const baseRef = ascent?.descentStagePosEnuM ?? terrainMeta.actualTranquilityBaseEnuM;
          const sep = vec3Length(vec3Sub(vehiclePos, baseRef));
          const blend = isStaged && sep < 2_000 ? 0.36 * clamp((2_000 - sep) / 1_500, 0, 1) : 0;
          const target = vec3Lerp(vehiclePos, baseRef, blend);
          const baseSpan = Math.max(framedChaseDistanceM ?? 24, sep * 1.15);
          const autoDist = clamp(baseSpan * p.distanceM, 16, 8_000);
          const offset = computeEnuOrbitOffset(p.azimuthRad, p.elevationRad, autoDist);
          const pos = clampAboveLunarSurface(vec3Add(target, offset), 1.5, terrainMeta);
          return { pos, target, up: [0, 0, 1], fovDeg: p.fovDeg, floorClearanceM: 1.5 };
        }

        case "FREE_ORBIT": {
          const site = ascent?.descentStagePosEnuM ?? terrainMeta.actualTranquilityBaseEnuM;
          const distToSite = vec3Length(vec3Sub(vehiclePos, site));
          const blendToSite = 0.35 * clamp((1_600 - distToSite) / 600, 0, 1);
          const target = vec3Lerp(vehiclePos, site, blendToSite);
          const offset = computeEnuOrbitOffset(p.azimuthRad, p.elevationRad, p.distanceM);
          const pos = clampAboveLunarSurface(vec3Add(target, offset), 3.0, terrainMeta);
          return { pos, target, up: [0, 0, 1], fovDeg: p.fovDeg, floorClearanceM: 3.0 };
        }
      }
    }

    // -------------------------------------------------------------------------
    // FRAME B: MOON_INERTIAL (ASCENT_ORBIT -> CSI -> CDH -> TPI -> TPF -> DOCKING)
    // Strictly vehicle-relative coordinates (`vehicle CG = [0, 0, 0]`) for zero
    // Float32 jitter at ~1,850 km selenocentric radius!
    // -------------------------------------------------------------------------
    const originMci = vehiclePos;
    const toMoon = vec3Normalize([-originMci[0], -originMci[1], -originMci[2]], [-1, 0, 0]);
    const awayFromMoonAz = Math.atan2(-toMoon[1], -toMoon[0]);
    const orbitalUp: Vec3Mut = [0, 0, 1];
    const cgRot = snapshot ? quatRotateVec3(attitude, snapshot.vehicle.mass.cgBodyM) : [0, 0, 0];
    const structOriginVehRel: Vec3 = [-cgRot[0], -cgRot[1], -cgRot[2]];

    let csmVehRel: Vec3Mut | null = null;
    let csmRangeM = Number.POSITIVE_INFINITY;
    if (csmComp) {
      const dx = csmComp.positionM[0] - originMci[0];
      const dy = csmComp.positionM[1] - originMci[1];
      const dz = csmComp.positionM[2] - originMci[2];
      if (Number.isFinite(dx) && Number.isFinite(dy) && Number.isFinite(dz)) {
        csmVehRel = [dx, dy, dz];
        csmRangeM = Math.hypot(dx, dy, dz);
      }
    }

    // Center combined Eagle + Columbia docked stack symmetrically when hard-docked
    const dockedCenterOffset: Vec3Mut = isDocked
      ? vec3Scale(vec3Normalize(quatRotateVec3(attitude, [0, 0, 1])), 5.0)
      : [0, 0, 0];

    switch (mode) {
      case "CHASE_ORBIT": {
        let target: Vec3Mut = [dockedCenterOffset[0], dockedCenterOffset[1], dockedCenterOffset[2]];
        if (
          !isDocked &&
          (snapshot?.phase === "LUNAR_DOCKING" || snapshot?.phase === "TPF_BRAKING") &&
          csmVehRel &&
          csmRangeM > 1 &&
          csmRangeM <= 160
        ) {
          const blend = 0.38 * clamp((160 - csmRangeM) / 40, 0, 1);
          target = vec3Scale(csmVehRel, blend);
        }
        const effDist = clamp(framedChaseDistanceM ?? p.distanceM, p.minDistM, p.maxDistM);
        const offset = computeEnuOrbitOffset(
          awayFromMoonAz + p.azimuthRad,
          p.elevationRad,
          effDist
        );
        return {
          pos: vec3Add(target, offset),
          target,
          up: orbitalUp,
          fovDeg: p.fovDeg,
          floorClearanceM: 0,
        };
      }

      case "COCKPIT_LPD": {
        // Overhead rendezvous window looking along +Z toward Columbia / docking drogue
        const pos = bodyPointToWorldEnu(
          LM_GEOMETRY_CONSTANTS.rendezvousWindowEyeBodyM,
          structOriginVehRel,
          attitude
        );
        const lookDirBody: Vec3 = vec3Normalize([
          Math.sin(p.elevationRad),
          Math.sin(p.azimuthRad) * Math.cos(p.elevationRad),
          Math.cos(p.elevationRad) * Math.cos(p.azimuthRad),
        ]);
        const dirMci = vec3Normalize(quatRotateVec3(attitude, lookDirBody), [0, 0, 1]);
        const target = vec3Add(pos, vec3Scale(dirMci, p.distanceM));
        const up = vec3Normalize(quatRotateVec3(attitude, [-1, 0, 0]), [0, 0, 1]);
        return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
      }

      case "SURFACE_TRACK": {
        // Moon-anchored orbital tracker positioned on the anti-Moon (far) side of Eagle
        // looking *through* Eagle toward the glowing 3D Moon sphere (remapping ENU default -2.25 -> +0.34)
        const target: Vec3Mut = [
          dockedCenterOffset[0],
          dockedCenterOffset[1],
          dockedCenterOffset[2],
        ];
        const dist = clamp(
          Math.max(p.distanceM, framedChaseDistanceM ?? 28),
          p.minDistM,
          p.maxDistM
        );
        const offset = computeEnuOrbitOffset(
          awayFromMoonAz + (p.azimuthRad + 2.25) + 0.34,
          p.elevationRad,
          dist
        );
        return {
          pos: vec3Add(target, offset),
          target,
          up: orbitalUp,
          fovDeg: p.fovDeg,
          floorClearanceM: 0,
        };
      }

      case "RADAR_BEAM": {
        // Rendezvous Radar RF tracking beam / docking corridor framing
        let target: Vec3Mut = [dockedCenterOffset[0], dockedCenterOffset[1], dockedCenterOffset[2]];
        let axisDir: Vec3Mut = vec3Normalize(quatRotateVec3(attitude, [0, 0, 1]), [1, 0, 0]);
        let baseDist = framedChaseDistanceM ?? 32;

        if (!isDocked && csmVehRel && csmRangeM > 1) {
          axisDir = vec3Normalize(csmVehRel, axisDir);
          if (csmRangeM <= 4_000) {
            // Close TPF / Docking corridor: frame both Eagle & Columbia along the alignment sightline!
            target = vec3Scale(csmVehRel, 0.42);
            baseDist = Math.max(baseDist, csmRangeM * 1.45);
          } else {
            // Long-range CSI / CDH / TPI: sit off-axis behind Eagle looking down the RR RF beam!
            baseDist = Math.max(baseDist, 36);
          }
        }

        const autoDist = clamp(baseDist * p.distanceM, 14, 18_000);
        const baseAz = Math.atan2(-axisDir[1], -axisDir[0]);
        const offset = computeEnuOrbitOffset(baseAz + p.azimuthRad, p.elevationRad, autoDist);
        return {
          pos: vec3Add(target, offset),
          target,
          up: orbitalUp,
          fovDeg: p.fovDeg,
          floorClearanceM: 0,
        };
      }

      case "FREE_ORBIT": {
        // Wide lunar orbital overview showing both Eagle and Columbia against the 3D Moon
        let target: Vec3Mut = [dockedCenterOffset[0], dockedCenterOffset[1], dockedCenterOffset[2]];
        let effDist = p.distanceM;
        if (!isDocked && csmVehRel && csmRangeM > 50 && csmRangeM < 25_000) {
          target = vec3Scale(csmVehRel, 0.35);
          effDist = Math.max(effDist, csmRangeM * 1.65);
        }
        const offset = computeEnuOrbitOffset(p.azimuthRad, p.elevationRad, effDist);
        return {
          pos: vec3Add(target, offset),
          target,
          up: orbitalUp,
          fovDeg: p.fovDeg,
          floorClearanceM: 0,
        };
      }
    }
  },

  computeNearFar(mode, activeDistanceM): [number, number] {
    const far = Math.max(25_000_000, activeDistanceM * 35);
    if (mode === "COCKPIT_LPD") {
      return [0.18, far];
    }
    const near = clamp(activeDistanceM * 0.015, 0.25, 25_000);
    return [near, far];
  },
};

/** Clamp a world position strictly above Earth's mean sea-level surface (`z = 0` MSL) by `minClearanceM`. */
function clampAboveOceanSurface(posEnuM: Vec3Mut, minClearanceM: number): Vec3Mut {
  if (minClearanceM <= 0) {
    return posEnuM;
  }
  const rx = posEnuM[0];
  const ry = posEnuM[1];
  const rz = posEnuM[2] + EARTH_RADIUS;
  const r = Math.hypot(rx, ry, rz);
  const minR = EARTH_RADIUS + minClearanceM;
  if (r < minR && r > 1) {
    const scale = minR / r;
    return [rx * scale, ry * scale, rz * scale - EARTH_RADIUS];
  }
  return posEnuM;
}

/**
 * Camera profile for Apollo 11 Stage 5: TEI, Reentry & Splashdown
 * (`TEI_REENTRY_SPLASHDOWN`), seamlessly spanning BOTH:
 * - `EARTH_INERTIAL` (`LM_JETTISON`, `TEI_BURN`, `TRANSEARTH_COAST`, `MCC_RETURN_BURN`,
 *   `SM_JETTISON`): strictly vehicle-relative coordinates (`vehicle CG = [0, 0, 0]`)
 *   for zero Float32 jitter across the 384,400 km return corridor.
 * - `EARTH_RECOVERY_ENU` (`ENTRY_INTERFACE`, `ENTRY_PLASMA`, `DROGUE_DEPLOY`,
 *   `MAIN_CHUTES`, `SPLASHDOWN`): world Pacific Recovery ENU coordinates with
 *   exact ocean-surface clearance and USS Hornet (CV-12) carrier tracking!
 */
const TEI_REENTRY_CAMERA_PROFILE: CameraStageProfile = {
  stageId: "TEI_REENTRY_SPLASHDOWN",
  bodyRadiusM: EARTH_RADIUS,

  getVehicleBoundingRadiusM(snapshot): number {
    if (!snapshot) {
      return 7.0;
    }
    const phase = snapshot.phase;
    if (phase === "SPLASHDOWN" || snapshot.reentry?.splashedDown) {
      return 7.5;
    }
    if (phase === "MAIN_CHUTES") {
      // CM-107 + three massive 25.4 m Ringsail main parachutes (full 3-chute canopy!)
      return 34.0;
    }
    if (phase === "DROGUE_DEPLOY") {
      // CM-107 + twin conical ribbon drogue parachutes & risers
      return 14.0;
    }
    if (phase === "ENTRY_INTERFACE" || phase === "ENTRY_PLASMA") {
      // CM-107 Solo + hypersonic plasma bow shock & turbulent wake
      return 6.5;
    }
    if (phase === "SM_JETTISON") {
      // CM-107 + separating Service Module framing
      return 9.5;
    }
    if (phase === "LM_JETTISON" && snapshot.reentry?.lmJettisoned === false) {
      // Docked CSM-107 + LM-5 Ascent Stage (exact match to Stage 4 DOCKED_LUNAR_ORBIT 10.5 m!)
      return 10.5;
    }
    // LM_JETTISON (post-sep), TEI_BURN, TRANSEARTH_COAST, MCC_RETURN_BURN: full CSM-107 Columbia
    return 7.0;
  },

  createInitialModeParams(): Record<CameraMode, ModeOrbitParams> {
    return {
      CHASE_ORBIT: {
        azimuthRad: -0.76,
        elevationRad: 0.28,
        distanceM: 32,
        fovDeg: 46,
        minDistM: 6,
        maxDistM: 2_500,
        minElRad: -1.46,
        maxElRad: 1.48,
      },
      COCKPIT_LPD: {
        // CM window view looking out through space, entry plasma, horizon, and Pacific Ocean
        azimuthRad: 0,
        elevationRad: 0,
        distanceM: 180,
        fovDeg: 58,
        minDistM: 10,
        maxDistM: 50_000,
        minElRad: -0.45,
        maxElRad: 0.45,
      },
      SURFACE_TRACK: {
        // Earth/Moon corridor tracker in ECI, or USS Hornet (CV-12) recovery ship tracker in ENU
        azimuthRad: 0.34,
        elevationRad: 0.14,
        distanceM: 42,
        fovDeg: 42,
        minDistM: 8,
        maxDistM: 2_500,
        minElRad: -1.35,
        maxElRad: 1.35,
      },
      RADAR_BEAM: {
        // Burn / Entry velocity axis view framing SPS plume, bow shock wake, or chute risers
        azimuthRad: -0.62,
        elevationRad: 0.22,
        distanceM: 36,
        fovDeg: 48,
        minDistM: 8,
        maxDistM: 2_500,
        minElRad: -1.35,
        maxElRad: 1.35,
      },
      FREE_ORBIT: {
        // Real-scale KSP Map / System View in ECI, or Pacific splashdown & USS Hornet in ENU
        azimuthRad: -0.92,
        elevationRad: 0.42,
        distanceM: 480,
        zoomFactor: 1.0,
        fovDeg: 50,
        minDistM: 12,
        maxDistM: ECI_MAP_MAX_DIST_M,
        minElRad: -1.48,
        maxElRad: 1.48,
      },
    };
  },

  evaluateLocalUp(posEnuM): Vec3Mut {
    return evaluateEarthLocalUpEnu(posEnuM);
  },

  clampAboveSurface(posEnuM, clearanceM, _terrainMeta, snapshot, mode): Vec3Mut {
    const phase = snapshot?.phase;
    const isRecoveryEnu =
      snapshot?.stage?.frame?.id === "EARTH_RECOVERY_ENU" ||
      (snapshot?.stage?.frame?.id !== "EARTH_INERTIAL" &&
        (phase === "ENTRY_INTERFACE" ||
          phase === "ENTRY_PLASMA" ||
          phase === "DROGUE_DEPLOY" ||
          phase === "MAIN_CHUTES" ||
          phase === "SPLASHDOWN"));
    if (isRecoveryEnu || (!snapshot && clearanceM > 0)) {
      return clampAboveOceanSurface(posEnuM, clearanceM);
    }
    return clampOutsideEarthAndMoonEci(posEnuM, clearanceM, snapshot, mode);
  },

  computeDesiredPose(
    mode,
    p,
    snapshot,
    _terrainMeta,
    framedChaseDistanceM,
    viewport,
    mapFocus
  ): CameraDesiredPose {
    const vp = viewport ?? DEFAULT_CAMERA_VIEWPORT;
    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 120_000];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const reentry = snapshot?.reentry;
    const cislunar = snapshot?.cislunar;
    const phase = snapshot?.phase;
    const isRecoveryEnu =
      snapshot?.stage?.frame?.id === "EARTH_RECOVERY_ENU" ||
      (snapshot?.stage?.frame?.id !== "EARTH_INERTIAL" &&
        (phase === "ENTRY_INTERFACE" ||
          phase === "ENTRY_PLASMA" ||
          phase === "DROGUE_DEPLOY" ||
          phase === "MAIN_CHUTES" ||
          phase === "SPLASHDOWN"));
    const isCmSolo = isRecoveryEnu || reentry?.smJettisoned === true;
    const rawCg: Vec3 = snapshot ? snapshot.vehicle.mass.cgBodyM : [0, 0, 0];
    const safeCg: Vec3 =
      isCmSolo && Math.hypot(rawCg[0], rawCg[1], rawCg[2]) > 2.0 ? [0, 0, 0] : rawCg;

    // -------------------------------------------------------------------------
    // FRAME A: `EARTH_INERTIAL` (LM_JETTISON -> TEI -> COAST -> MCC -> SM_JETTISON)
    // Strictly vehicle-relative coordinates (`vehicle CG = [0, 0, 0]`)
    // -------------------------------------------------------------------------
    if (!isRecoveryEnu) {
      const originEci = vehiclePos;
      const moonPosEci: Vec3 = cislunar ? cislunar.moonPositionEciM : [EARTH_MOON_DISTANCE_M, 0, 0];
      const distToEarth = vec3Length(originEci);
      const distToMoon = vec3Length(vec3Sub(moonPosEci, originEci));
      const isMoonDom = distToMoon < 66_000_000 && distToMoon < distToEarth;
      const toDominantBody = vec3Normalize(
        isMoonDom ? vec3Sub(moonPosEci, originEci) : [-originEci[0], -originEci[1], -originEci[2]],
        [-1, 0, 0]
      );
      const awayBodyAz = Math.atan2(-toDominantBody[1], -toDominantBody[0]);
      const orbitalUp: Vec3Mut = [0, 0, 1];
      const cgRot = quatRotateVec3(attitude, safeCg);
      const structOriginVehRel: Vec3 = [-cgRot[0], -cgRot[1], -cgRot[2]];

      switch (mode) {
        case "CHASE_ORBIT": {
          const target: Vec3Mut = [0, 0, 0];
          const effDist = clamp(framedChaseDistanceM ?? p.distanceM, p.minDistM, p.maxDistM);
          const offset = computeEnuOrbitOffset(awayBodyAz + p.azimuthRad, p.elevationRad, effDist);
          const pos = clampOutsideEarthAndMoonEci(vec3Add(target, offset), 0, snapshot, mode);
          return {
            pos,
            target,
            up: orbitalUp,
            fovDeg: p.fovDeg,
            floorClearanceM: 0,
            smoothTarget: true,
          };
        }

        case "COCKPIT_LPD": {
          const eyeBody = isCmSolo
            ? CM_REENTRY_GEOMETRY_CONSTANTS.cmSoloWindowEyeBodyM
            : CSM_GEOMETRY_CONSTANTS.cmRendezvousEyeBodyM;
          const pos = bodyPointToWorldEnu(eyeBody, structOriginVehRel, attitude);
          const lookDirBody: Vec3 = vec3Normalize([
            Math.sin(p.elevationRad),
            Math.sin(p.azimuthRad) * Math.cos(p.elevationRad),
            Math.cos(p.elevationRad) * Math.cos(p.azimuthRad),
          ]);
          const dirEci = vec3Normalize(quatRotateVec3(attitude, lookDirBody), [0, 0, 1]);
          const target = vec3Add(pos, vec3Scale(dirEci, p.distanceM));
          const up = vec3Normalize(quatRotateVec3(attitude, [1, 0, 0]), [0, 0, 1]);
          return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
        }

        case "SURFACE_TRACK": {
          const target: Vec3Mut = [0, 0, 0];
          const dist = clamp(
            Math.max(p.distanceM, framedChaseDistanceM ?? 32),
            p.minDistM,
            p.maxDistM
          );
          const offset = computeEnuOrbitOffset(awayBodyAz + p.azimuthRad, p.elevationRad, dist);
          const pos = clampOutsideEarthAndMoonEci(vec3Add(target, offset), 0, snapshot);
          return {
            pos,
            target,
            up: orbitalUp,
            fovDeg: p.fovDeg,
            floorClearanceM: 0,
            smoothTarget: true,
          };
        }

        case "RADAR_BEAM": {
          let target: Vec3Mut = [0, 0, 0];
          let axisDir: Vec3Mut = vec3Normalize(quatRotateVec3(attitude, [0, 0, 1]), [1, 0, 0]);
          if (snapshot) {
            const vel = snapshot.vehicle.velocityEnuMps;
            if (vec3Length(vel) > 1.0) {
              axisDir = vec3Normalize(vel, axisDir);
            }
          }
          if (phase === "SM_JETTISON" && snapshot?.companionBodies) {
            for (let i = 0; i < snapshot.companionBodies.length; i++) {
              const comp = snapshot.companionBodies[i];
              if (!comp.docked && comp.id === "sm-jettisoned") {
                const sepRel: Vec3Mut = [
                  comp.positionM[0] - originEci[0],
                  comp.positionM[1] - originEci[1],
                  comp.positionM[2] - originEci[2],
                ];
                const sepDist = vec3Length(sepRel);
                if (sepDist > 1 && sepDist < 2_000) {
                  target = vec3Scale(sepRel, 0.35);
                  axisDir = vec3Normalize(sepRel, axisDir);
                }
                break;
              }
            }
          }
          const baseAz = Math.atan2(-axisDir[1], -axisDir[0]);
          const dist = clamp(
            Math.max(p.distanceM, framedChaseDistanceM ?? 36),
            p.minDistM,
            p.maxDistM
          );
          const offset = computeEnuOrbitOffset(baseAz + p.azimuthRad, p.elevationRad, dist);
          const pos = clampOutsideEarthAndMoonEci(vec3Add(target, offset), 0, snapshot);
          return {
            pos,
            target,
            up: orbitalUp,
            fovDeg: p.fovDeg,
            floorClearanceM: 0,
            smoothTarget: true,
          };
        }

        case "FREE_ORBIT": {
          // Real-Scale KSP Map / System View during transearth ECI return
          return computeEciMapPose(
            p,
            originEci,
            moonPosEci,
            snapshot,
            vp,
            mapFocus ?? "SYSTEM",
            0.92,
            0.2
          );
        }
      }
    }

    // -------------------------------------------------------------------------
    // FRAME B: `EARTH_RECOVERY_ENU` (ENTRY_INTERFACE -> PLASMA -> CHUTES -> SPLASHDOWN)
    // World Pacific Recovery ENU coordinates (`z = 0` MSL, USS Hornet at `[420, 140, 0]`)
    // -------------------------------------------------------------------------
    const localUp = evaluateEarthLocalUpEnu(vehiclePos);
    const drogueF = reentry && !reentry.splashedDown ? clamp(reentry.drogueDeployFrac, 0, 1) : 0;
    const mainF = reentry && !reentry.splashedDown ? clamp(reentry.mainChutesDeployFrac, 0, 1) : 0;
    // Shift look-at target gently upward under parachutes so massive 25.4 m canopies stay centered!
    const chuteCenterBiasM = mainF * 18.0 + drogueF * (1 - mainF) * 6.0;
    const focusPos = vec3Add(vehiclePos, vec3Scale(localUp, chuteCenterBiasM));

    switch (mode) {
      case "CHASE_ORBIT": {
        const chaseDist = clamp(framedChaseDistanceM ?? p.distanceM, p.minDistM, p.maxDistM);
        const offset = computeLocalTangentOrbitOffset(
          p.azimuthRad,
          p.elevationRad,
          chaseDist,
          localUp
        );
        const pos = clampAboveOceanSurface(vec3Add(focusPos, offset), 1.8);
        return { pos, target: focusPos, up: localUp, fovDeg: p.fovDeg, floorClearanceM: 1.8 };
      }

      case "COCKPIT_LPD": {
        // Mounted at CM-107 Solo crew window looking outward through plasma / horizon / Pacific Ocean
        const structOrigin = lmStructuralOriginEnu(vehiclePos, attitude, safeCg);
        const pos = bodyPointToWorldEnu(
          CM_REENTRY_GEOMETRY_CONSTANTS.cmSoloWindowEyeBodyM,
          structOrigin,
          attitude
        );
        const basePitchRad = CM_REENTRY_GEOMETRY_CONSTANTS.cmSoloWindowPitchRad + p.elevationRad;
        const lookYawRad = CM_REENTRY_GEOMETRY_CONSTANTS.cmSoloWindowYawRad + p.azimuthRad;
        const dirBody: Vec3 = [
          Math.cos(basePitchRad) * Math.cos(lookYawRad),
          Math.cos(basePitchRad) * Math.sin(lookYawRad),
          Math.sin(basePitchRad),
        ];
        const dirEnu = vec3Normalize(quatRotateVec3(attitude, dirBody), [1, 0, 0]);
        const target = vec3Add(pos, vec3Scale(dirEnu, Math.max(80, p.distanceM)));
        const up = vec3Normalize(quatRotateVec3(attitude, [0, 0, 1]), localUp);
        return { pos, target, up, fovDeg: p.fovDeg, floorClearanceM: 0 };
      }

      case "SURFACE_TRACK": {
        // Recovery observer aboard USS Hornet (CV-12) flight deck tracking CM-107 within recovery
        // horizon (~180 km), and an Earth-limb corridor tracker when CM-107 is still over the horizon!
        const hornet = CM_REENTRY_GEOMETRY_CONSTANTS.hornetPositionEnuM;
        const obsDist = clamp(p.distanceM, 12, 160);
        const obsX = hornet[0] + Math.cos(p.azimuthRad) * obsDist * 0.25;
        const obsY = hornet[1] + Math.sin(p.azimuthRad) * obsDist * 0.25;
        const seaZ = earthCurvatureDropM(obsX, obsY);
        const eyeHeight =
          CM_REENTRY_GEOMETRY_CONSTANTS.hornetDeckHeightM +
          6.0 +
          Math.sin(clamp(p.elevationRad, 0, 0.75)) * 24.0;
        const hornetEye: Vec3Mut = [obsX, obsY, seaZ + eyeHeight];
        const slantDist = vec3Length(vec3Sub(focusPos, hornetEye));

        if (slantDist > 180_000) {
          // Over-the-horizon high-altitude entry: sit behind/above CM-107 looking through the
          // capsule toward the curved Earth limb & Pacific recovery zone with zero Earth occlusion!
          const localEast = vec3Normalize(vec3Cross([0, 1, 0], localUp), [1, 0, 0]);
          const localNorth = vec3Cross(localUp, localEast);
          const toZone = vec3Sub(hornetEye, focusPos);
          const zEast =
            toZone[0] * localEast[0] + toZone[1] * localEast[1] + toZone[2] * localEast[2];
          const zNorth =
            toZone[0] * localNorth[0] + toZone[1] * localNorth[1] + toZone[2] * localNorth[2];
          const backAz = Math.atan2(-zNorth, -zEast);
          const corridorDist = clamp(
            Math.max(p.distanceM, framedChaseDistanceM ?? 32),
            p.minDistM,
            500_000
          );
          const offset = computeLocalTangentOrbitOffset(
            backAz + p.azimuthRad,
            Math.max(0.18, p.elevationRad),
            corridorDist,
            localUp
          );
          const pos = clampAboveOceanSurface(vec3Add(focusPos, offset), 10.0);
          return { pos, target: focusPos, up: localUp, fovDeg: p.fovDeg, floorClearanceM: 10.0 };
        }

        const teleT = clamp((slantDist - 250) / 16_000, 0, 1);
        const fovDeg = clamp(44 - teleT * 26, 18, 46);
        return { pos: hornetEye, target: focusPos, up: [0, 0, 1], fovDeg, floorClearanceM: 0 };
      }

      case "RADAR_BEAM": {
        // Entry / Wake Axis view: sits obliquely forward/quartering +vel during entry so the camera
        // frames the glowing AVCOAT heat shield, detached plasma bow shock & trailing ionized wake!
        let axisAz = p.azimuthRad;
        if (snapshot && mainF < 0.2 && !reentry?.splashedDown) {
          const vel = snapshot.vehicle.velocityEnuMps;
          const localEast = vec3Normalize(vec3Cross([0, 1, 0], localUp), [1, 0, 0]);
          const localNorth = vec3Cross(localUp, localEast);
          const vEast = vel[0] * localEast[0] + vel[1] * localEast[1] + vel[2] * localEast[2];
          const vNorth = vel[0] * localNorth[0] + vel[1] * localNorth[1] + vel[2] * localNorth[2];
          if (Math.hypot(vEast, vNorth) > 10) {
            axisAz = Math.atan2(vNorth, vEast) + p.azimuthRad;
          }
        }
        const dist = clamp(
          Math.max(p.distanceM, framedChaseDistanceM ?? 24),
          p.minDistM,
          2_500_000
        );
        const offset = computeLocalTangentOrbitOffset(axisAz, p.elevationRad, dist, localUp);
        const pos = clampAboveOceanSurface(vec3Add(focusPos, offset), 2.0);
        return { pos, target: focusPos, up: localUp, fovDeg: p.fovDeg, floorClearanceM: 2.0 };
      }

      case "FREE_ORBIT": {
        // Wide Pacific recovery overview blending smoothly toward recovery zone near splashdown
        const hornet = CM_REENTRY_GEOMETRY_CONSTANTS.hornetPositionEnuM;
        const distToZone = vec3Length(vehiclePos);
        const zoneBlend = 0.35 * clamp((2_400 - distToZone) / 1_600, 0, 1);
        const midZone: Vec3 = [hornet[0] * 0.45, hornet[1] * 0.45, 0];
        const target = vec3Lerp(focusPos, midZone, zoneBlend);
        const dist = clamp(
          Math.max(p.distanceM, framedChaseDistanceM ?? 45),
          p.minDistM,
          2_500_000
        );
        const offset = computeLocalTangentOrbitOffset(p.azimuthRad, p.elevationRad, dist, localUp);
        const pos = clampAboveOceanSurface(vec3Add(target, offset), 3.0);
        return { pos, target, up: localUp, fovDeg: p.fovDeg, floorClearanceM: 3.0 };
      }
    }
  },

  computeNearFar(mode, activeDistanceM, snapshot): [number, number] {
    const phase = snapshot?.phase;
    const isRecoveryEnu =
      snapshot?.stage?.frame?.id === "EARTH_RECOVERY_ENU" ||
      (snapshot?.stage?.frame?.id !== "EARTH_INERTIAL" &&
        (phase === "ENTRY_INTERFACE" ||
          phase === "ENTRY_PLASMA" ||
          phase === "DROGUE_DEPLOY" ||
          phase === "MAIN_CHUTES" ||
          phase === "SPLASHDOWN"));
    if (isRecoveryEnu) {
      const far = computeBodyScaledFarM(activeDistanceM, EARTH_RADIUS, 0.72, 4_500_000);
      if (mode === "COCKPIT_LPD") {
        return [0.2, far];
      }
      const near = clamp(activeDistanceM * 0.015, 0.25, 1_500);
      return [near, far];
    }
    return computeCislunarNearFar(mode, activeDistanceM);
  },
};

/** Registry of data-driven camera profiles keyed by `MissionStageId`. */
export const CAMERA_STAGE_PROFILES: Readonly<Partial<Record<MissionStageId, CameraStageProfile>>> =
  {
    POWERED_DESCENT: POWERED_DESCENT_CAMERA_PROFILE,
    LAUNCH_TLI: LAUNCH_TLI_CAMERA_PROFILE,
    CISLUNAR_LOI: CISLUNAR_LOI_CAMERA_PROFILE,
    LUNAR_ASCENT_RENDEZVOUS: LUNAR_ASCENT_CAMERA_PROFILE,
    TEI_REENTRY_SPLASHDOWN: TEI_REENTRY_CAMERA_PROFILE,
  };

/** Look up the `CameraStageProfile` for `stageId` (falling back to `POWERED_DESCENT`). */
export function getCameraStageProfile(stageId: MissionStageId): CameraStageProfile {
  return CAMERA_STAGE_PROFILES[stageId] ?? POWERED_DESCENT_CAMERA_PROFILE;
}

function resolveCameraStageId(snapshot: ObservatorySnapshot | null): MissionStageId {
  if (!snapshot) {
    return "POWERED_DESCENT";
  }
  if (snapshot.stage?.id) {
    return snapshot.stage.id;
  }
  if (isReentryStageSnapshot(snapshot)) {
    return "TEI_REENTRY_SPLASHDOWN";
  }
  if (isAscentStageSnapshot(snapshot)) {
    return "LUNAR_ASCENT_RENDEZVOUS";
  }
  if (isCislunarStageSnapshot(snapshot)) {
    return "CISLUNAR_LOI";
  }
  if (isLaunchStageSnapshot(snapshot)) {
    return "LAUNCH_TLI";
  }
  return "POWERED_DESCENT";
}

/**
 * Pure-TS camera controller computing exact float64 ENU camera state, up vector,
 * and adaptive depth clip planes across all 5 observatory modes and all mission stages.
 */
export class CameraController {
  private mode: CameraMode = "CHASE_ORBIT";
  private mapFocus: MapFocusTarget = "SYSTEM";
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
  private activeDistanceM = 45;
  private activeFovDeg = 46;
  private hasInitializedPosition = false;
  /** Most recent reference frame ID, used to snap cleanly on internal ENU <-> MCI handoffs. */
  private lastFrameId: ReferenceFrameId | null = null;
  /** Most recent telemetry snapshot (used for frame-aware clip planes and map zoom bounds). */
  private lastSnapshot: ObservatorySnapshot | null = null;
  /** Viewport aspect ratio (`cssWidth / cssHeight`), updated on resize. */
  private viewportAspect = 16 / 9;
  /** Unobstructed clear horizontal/vertical viewport fractions between HUD docks. */
  private clearWidthRatio = 0.56;
  private clearHeightRatio = 0.84;
  /** Reusable viewport metrics object passed to `computeDesiredPose` (zero per-frame allocations). */
  private readonly viewportMetrics: {
    aspect: number;
    clearWidthRatio: number;
    clearHeightRatio: number;
  } = {
    aspect: 16 / 9,
    clearWidthRatio: 0.56,
    clearHeightRatio: 0.84,
  };
  /** Most recent active vehicle bounding radius (m), used to bound zoomFactor accurately. */
  private lastBoundingRadiusM: number | null = null;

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

  /** Update viewport aspect ratio (`width / height`) so framing adapts to narrow/portrait displays. */
  setViewportGeometry(aspect: number, clearWidthRatio?: number, clearHeightRatio?: number): void {
    if (Number.isFinite(aspect) && aspect > 0) {
      this.viewportAspect = clamp(aspect, 0.35, 4.0);
      this.viewportMetrics.aspect = this.viewportAspect;
    }
    if (clearWidthRatio !== undefined && Number.isFinite(clearWidthRatio)) {
      this.clearWidthRatio = clamp(clearWidthRatio, 0.22, 1.0);
      this.viewportMetrics.clearWidthRatio = this.clearWidthRatio;
    }
    if (clearHeightRatio !== undefined && Number.isFinite(clearHeightRatio)) {
      this.clearHeightRatio = clamp(clearHeightRatio, 0.35, 1.0);
      this.viewportMetrics.clearHeightRatio = this.clearHeightRatio;
    }
  }

  /** Update unobstructed HUD viewport safe-area ratios when desktop docks open/close or resize. */
  setViewportSafeArea(area: ViewportSafeArea): void {
    this.setViewportGeometry(this.viewportAspect, area.clearWidthRatio, area.clearHeightRatio);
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

  /** Set KSP-style Map / System View focus target (`SYSTEM` | `EARTH` | `SHIP` | `MOON`). */
  setMapFocus(focus: MapFocusTarget): void {
    if (this.mapFocus === focus) {
      return;
    }
    this.mapFocus = focus;
    // Reset FREE_ORBIT zoomFactor to 1.0 on ECI stages so switching focus frames cleanly (smoothly damped)
    const cislunarParams = this.modeParamsByStage.get("CISLUNAR_LOI");
    if (cislunarParams) {
      cislunarParams.FREE_ORBIT.zoomFactor = 1.0;
    }
    const reentryParams = this.modeParamsByStage.get("TEI_REENTRY_SPLASHDOWN");
    if (reentryParams) {
      reentryParams.FREE_ORBIT.zoomFactor = 1.0;
    }
  }

  /** Read current Map / System View focus target. */
  getMapFocus(): MapFocusTarget {
    return this.mapFocus;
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
    if (this.mode === "CHASE_ORBIT") {
      const refRadius =
        this.lastBoundingRadiusM ?? this.activeProfile.getVehicleBoundingRadiusM(null);
      const baseDist = Math.max(
        1,
        computeFramedDistanceM(
          refRadius,
          p.fovDeg,
          this.viewportAspect,
          0.36,
          this.clearWidthRatio,
          this.clearHeightRatio
        )
      );
      const minZoom = p.minDistM / baseDist;
      const maxZoom = p.maxDistM / baseDist;
      p.zoomFactor = clamp((p.zoomFactor ?? 1) * factor, minZoom, maxZoom);
      return;
    }
    if (this.mode === "FREE_ORBIT") {
      const snap = this.lastSnapshot;
      const isReentryRecoveryEnu =
        this.stageId === "TEI_REENTRY_SPLASHDOWN" &&
        (snap?.stage?.frame?.id === "EARTH_RECOVERY_ENU" ||
          (snap?.stage?.frame?.id !== "EARTH_INERTIAL" &&
            (snap?.phase === "ENTRY_INTERFACE" ||
              snap?.phase === "ENTRY_PLASMA" ||
              snap?.phase === "DROGUE_DEPLOY" ||
              snap?.phase === "MAIN_CHUTES" ||
              snap?.phase === "SPLASHDOWN")));
      const isEciMap =
        this.stageId === "CISLUNAR_LOI" ||
        (this.stageId === "TEI_REENTRY_SPLASHDOWN" && !isReentryRecoveryEnu);
      if (isEciMap) {
        const originEci: Vec3 = snap ? snap.vehicle.positionEnuM : [EARTH_RADIUS + 185_200, 0, 0];
        const moonPosEci: Vec3 = snap?.cislunar
          ? snap.cislunar.moonPositionEciM
          : [EARTH_MOON_DISTANCE_M, 0, 0];
        const cfg = getEciMapFocusConfig(
          this.mapFocus,
          originEci,
          moonPosEci,
          p.fovDeg,
          this.viewportMetrics
        );
        const minZoom = cfg.minDistM / Math.max(1, cfg.defaultDistM);
        const maxZoom = cfg.maxDistM / Math.max(1, cfg.defaultDistM);
        p.zoomFactor = clamp((p.zoomFactor ?? 1) * factor, minZoom, maxZoom);
      } else {
        p.distanceM = clamp(
          p.distanceM * factor,
          p.minDistM,
          isReentryRecoveryEnu ? 2_500_000 : p.maxDistM
        );
        p.zoomFactor = clamp((p.zoomFactor ?? 1) * factor, 0.002, 4.0);
      }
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
    const nextFrameId = snapshot?.stage?.frame?.id ?? null;
    if (nextStageId !== this.stageId) {
      const prevParams = this.modeParamsByStage.get(this.stageId);
      const prevChaseZoom = prevParams?.CHASE_ORBIT.zoomFactor;
      const isContinuous = snapshot?.mission?.continuousMission === true;
      this.stageId = nextStageId;
      // Preserve a sensible clamped zoomFactor across continuous mission leg handoffs
      // (always overwriting stale cached zoomFactor even when previous stage used default 1.0)
      if (isContinuous) {
        const carriedZoom =
          prevChaseZoom !== undefined && Number.isFinite(prevChaseZoom) ? prevChaseZoom : 1;
        this.activeParams.CHASE_ORBIT.zoomFactor = clamp(carriedZoom, 0.55, 2.5);
      }
      // Snap cleanly when switching between stages of distinct reference frames/scales
      this.hasInitializedPosition = false;
    } else if (
      this.lastFrameId !== null &&
      nextFrameId !== null &&
      nextFrameId !== this.lastFrameId
    ) {
      // Internal reference frame handoff within a stage (e.g. MOON_TRANQUILITY_ENU -> MOON_INERTIAL):
      // preserve clamped zoomFactor, bound SURFACE_TRACK distance, and snap cleanly with zero jump!
      const curZoom = this.activeParams.CHASE_ORBIT.zoomFactor;
      if (curZoom !== undefined && Number.isFinite(curZoom)) {
        this.activeParams.CHASE_ORBIT.zoomFactor = clamp(curZoom, 0.55, 2.5);
      }
      const surfaceTrack = this.activeParams.SURFACE_TRACK;
      if (Number.isFinite(surfaceTrack.distanceM)) {
        surfaceTrack.distanceM = clamp(surfaceTrack.distanceM, 18, 450);
      }
      this.hasInitializedPosition = false;
    }
    if (nextFrameId !== null) {
      this.lastFrameId = nextFrameId;
    }
    this.lastSnapshot = snapshot;

    const profile = this.activeProfile;
    const params = this.activeParams[this.mode];
    const boundingRadiusM = profile.getVehicleBoundingRadiusM(snapshot);
    this.lastBoundingRadiusM = boundingRadiusM;
    const baseFramedDist = computeFramedDistanceM(
      boundingRadiusM,
      params.fovDeg,
      this.viewportAspect,
      0.36,
      this.clearWidthRatio,
      this.clearHeightRatio
    );
    const framedChaseDist =
      this.mode === "CHASE_ORBIT"
        ? clamp(baseFramedDist * (params.zoomFactor ?? 1), params.minDistM, params.maxDistM)
        : baseFramedDist;
    const desired = profile.computeDesiredPose(
      this.mode,
      params,
      snapshot,
      this.terrainMeta,
      framedChaseDist,
      this.viewportMetrics,
      this.mapFocus
    );
    this.applySmoothing(desired, profile, dtSec, snapshot);
  }

  /**
   * Shared exponential smoothing tail for exterior views and rigid snap for
   * cockpit / stage transitions, guaranteeing zero world-space target lag at
   * orbital velocities, smooth log-space distance transitions across multi-order
   * high-warp <-> close-up shifts, and strict surface/planetary-body clearance.
   */
  private applySmoothing(
    desired: CameraDesiredPose,
    profile: CameraStageProfile,
    dtSec: number,
    snapshot: ObservatorySnapshot | null
  ): void {
    const safeTarget: Vec3Mut = [
      Number.isFinite(desired.target[0]) ? desired.target[0] : 0,
      Number.isFinite(desired.target[1]) ? desired.target[1] : 0,
      Number.isFinite(desired.target[2]) ? desired.target[2] : 0,
    ];
    const safePos: Vec3Mut = [
      Number.isFinite(desired.pos[0]) ? desired.pos[0] : safeTarget[0] + 20,
      Number.isFinite(desired.pos[1]) ? desired.pos[1] : safeTarget[1] - 20,
      Number.isFinite(desired.pos[2]) ? desired.pos[2] : safeTarget[2] + 10,
    ];
    const safeUp: Vec3Mut = vec3Normalize(
      [
        Number.isFinite(desired.up[0]) ? desired.up[0] : 0,
        Number.isFinite(desired.up[1]) ? desired.up[1] : 0,
        Number.isFinite(desired.up[2]) ? desired.up[2] : 1,
      ],
      [0, 0, 1]
    );
    const safeFovDeg = Number.isFinite(desired.fovDeg) ? clamp(desired.fovDeg, 15, 110) : 46;

    const desiredOffset = vec3Sub(safePos, safeTarget);
    const shouldSnap = !this.hasInitializedPosition || this.mode === "COCKPIT_LPD";
    if (shouldSnap) {
      this.targetEnuM = safeTarget;
      this.offsetEnuM = desiredOffset;
      this.positionEnuM = safePos;
      this.upEnu = safeUp;
      this.activeFovDeg = safeFovDeg;
      this.hasInitializedPosition = true;
    } else {
      const safeDt = Number.isFinite(dtSec) ? clamp(dtSec, 0.001, 0.1) : 1 / 60;
      const alpha = 1 - Math.exp(-10 * safeDt);
      if (this.mode === "SURFACE_TRACK") {
        // Stationary ground observer: damp observer position smoothly while locking look-at target
        this.targetEnuM = desired.smoothTarget
          ? vec3Lerp(this.targetEnuM, safeTarget, alpha)
          : safeTarget;
        this.positionEnuM = profile.clampAboveSurface(
          vec3Lerp(this.positionEnuM, safePos, alpha),
          desired.floorClearanceM,
          this.terrainMeta,
          snapshot,
          this.mode
        );
        this.offsetEnuM = vec3Sub(this.positionEnuM, this.targetEnuM);
      } else {
        const curDist = vec3Length(this.offsetEnuM);
        const desDist = vec3Length(desiredOffset);
        const largeScaleShift =
          curDist > 0.1 && desDist > 0.1 && (desDist > curDist * 3 || curDist > desDist * 3);

        let nextDist: number;
        if (largeScaleShift) {
          // Logarithmic distance damping for smooth cinematic 35 m <-> 72,000 km <-> 1,250,000 km transitions
          const logAlpha = 1 - Math.exp(-6.0 * safeDt);
          const logNext =
            Math.log(Math.max(0.5, curDist)) +
            (Math.log(Math.max(0.5, desDist)) - Math.log(Math.max(0.5, curDist))) * logAlpha;
          nextDist = Math.exp(logNext);
          const curDir = vec3Normalize(this.offsetEnuM, [1, 0, 0]);
          const desDir = vec3Normalize(desiredOffset, curDir);
          const nextDir = vec3Normalize(vec3Lerp(curDir, desDir, alpha), desDir);
          this.offsetEnuM = vec3Scale(nextDir, nextDist);
        } else {
          this.offsetEnuM = vec3Lerp(this.offsetEnuM, desiredOffset, alpha);
          nextDist = vec3Length(this.offsetEnuM);
        }

        if (desired.smoothTarget) {
          if (nextDist < curDist && curDist > 0.1) {
            // Zooming in: shrink target offset at least in lockstep with distance so vehicle is centered on arrival
            const remainFrac = Math.min(1 - alpha, nextDist / curDist);
            this.targetEnuM = [
              safeTarget[0] + (this.targetEnuM[0] - safeTarget[0]) * remainFrac,
              safeTarget[1] + (this.targetEnuM[1] - safeTarget[1]) * remainFrac,
              safeTarget[2] + (this.targetEnuM[2] - safeTarget[2]) * remainFrac,
            ];
          } else if (desDist > curDist * 1.05 && desDist > 1) {
            // Zooming out: ramp target glide smoothly as camera pulls away from spacecraft
            const scaleBlend = Math.sqrt(clamp(nextDist / desDist, 0.001, 1));
            const targetAlpha = clamp(alpha * scaleBlend, 0.002, alpha);
            this.targetEnuM = vec3Lerp(this.targetEnuM, safeTarget, targetAlpha);
          } else {
            this.targetEnuM = vec3Lerp(this.targetEnuM, safeTarget, alpha);
          }
        } else {
          // World-space ENU modes: lock target onto vehicle with zero translational lag
          this.targetEnuM = safeTarget;
        }

        this.positionEnuM = profile.clampAboveSurface(
          vec3Add(this.targetEnuM, this.offsetEnuM),
          desired.floorClearanceM,
          this.terrainMeta,
          snapshot,
          this.mode
        );
      }
      this.upEnu = vec3Normalize(vec3Lerp(this.upEnu, safeUp, alpha));
      this.activeFovDeg = this.activeFovDeg + (safeFovDeg - this.activeFovDeg) * alpha;
    }

    const dist = vec3Length(vec3Sub(this.targetEnuM, this.positionEnuM));
    this.activeDistanceM = Number.isFinite(dist) ? Math.max(0.1, dist) : 20;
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
    const [rawNear, far] = this.activeProfile.computeNearFar(
      this.mode,
      this.activeDistanceM,
      this.lastSnapshot
    );
    if (this.mode !== "FREE_ORBIT") {
      return [rawNear, far];
    }
    const snap = this.lastSnapshot;
    const isReentryRecoveryEnu =
      this.stageId === "TEI_REENTRY_SPLASHDOWN" &&
      (snap?.stage?.frame?.id === "EARTH_RECOVERY_ENU" ||
        (snap?.stage?.frame?.id !== "EARTH_INERTIAL" &&
          (snap?.phase === "ENTRY_INTERFACE" ||
            snap?.phase === "ENTRY_PLASMA" ||
            snap?.phase === "DROGUE_DEPLOY" ||
            snap?.phase === "MAIN_CHUTES" ||
            snap?.phase === "SPLASHDOWN")));
    const isEciMap =
      this.stageId === "CISLUNAR_LOI" ||
      (this.stageId === "TEI_REENTRY_SPLASHDOWN" && !isReentryRecoveryEnu);
    if (!isEciMap) {
      return [rawNear, far];
    }

    const originEci: Vec3 = snap ? snap.vehicle.positionEnuM : [EARTH_RADIUS + 185_200, 0, 0];
    const moonPosEci: Vec3 = snap?.cislunar
      ? snap.cislunar.moonPositionEciM
      : [EARTH_MOON_DISTANCE_M, 0, 0];
    const camEciX = originEci[0] + this.positionEnuM[0];
    const camEciY = originEci[1] + this.positionEnuM[1];
    const camEciZ = originEci[2] + this.positionEnuM[2];
    const earthSurfaceClearanceM = Math.hypot(camEciX, camEciY, camEciZ) - EARTH_RADIUS;
    const moonSurfaceClearanceM =
      Math.hypot(camEciX - moonPosEci[0], camEciY - moonPosEci[1], camEciZ - moonPosEci[2]) -
      MOON_RADIUS;
    const minBodySurfaceClearanceM = Math.min(earthSurfaceClearanceM, moonSurfaceClearanceM);
    const near = Math.min(rawNear, Math.max(1_000, minBodySurfaceClearanceM * 0.35));
    return [near, far];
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
