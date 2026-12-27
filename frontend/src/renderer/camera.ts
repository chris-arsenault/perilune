/**
 * Five-mode Apollo 11 Observatory Camera Controller (pure TypeScript).
 *
 * Implements all 5 `CameraMode` presets with interactive orbit/zoom and
 * float64 world-space eye/target computation ready for camera-relative
 * float32 projection:
 *   - `CHASE_ORBIT`   : Smooth orbital chase around LM-5 Eagle
 *   - `COCKPIT_LPD`   : Commander's triangular port window looking down LPD sightline
 *   - `SURFACE_TRACK` : Ground observer near Tranquility Base tracking the descending LM
 *   - `RADAR_BEAM`    : Oblique framing of LM + 4 Landing Radar beams + ground lock spots
 *   - `FREE_ORBIT`    : Wide corridor/orbital overview of trajectory & curved lunar horizon
 */

import {
  DEG_TO_RAD,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  TRANQUILITY_TERRAIN_META,
  type CameraMode,
  type CameraState,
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

interface ModeOrbitParams {
  azimuthRad: number;
  elevationRad: number;
  distanceM: number;
  fovDeg: number;
  minDistM: number;
  maxDistM: number;
  minElRad: number;
  maxElRad: number;
}

function createInitialLunarModeParams(): Record<CameraMode, ModeOrbitParams> {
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
}

function createInitialLaunchModeParams(): Record<CameraMode, ModeOrbitParams> {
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
}

/** Compute an orbit offset around `localUp` in Earth's local tangent frame. */
function computeLocalTangentOrbitOffset(
  azimuthRad: number,
  elevationRad: number,
  distanceM: number,
  localUp: Vec3
): Vec3Mut {
  // Build local East / North tangent axes aligned smoothly with global ENU at KSC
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

/**
 * Pure-TS camera controller computing exact float64 ENU camera state, up vector,
 * and adaptive depth clip planes across all 5 observatory modes for both
 * Lunar Powered Descent (LM-5 Eagle) and Earth Saturn V Launch (LC-39A -> 185 km orbit).
 */
export class CameraController {
  private mode: CameraMode = "CHASE_ORBIT";
  private stageKind: "LUNAR" | "LAUNCH" = "LUNAR";
  private readonly lunarModeParams: Record<CameraMode, ModeOrbitParams> =
    createInitialLunarModeParams();
  private readonly launchModeParams: Record<CameraMode, ModeOrbitParams> =
    createInitialLaunchModeParams();
  private terrainMeta: TerrainPatchMeta = TRANQUILITY_TERRAIN_META;

  private positionEnuM: Vec3Mut = [12, -12, 16];
  private targetEnuM: Vec3Mut = [0, 0, 8];
  private offsetEnuM: Vec3Mut = [12, -12, 8];
  private upEnu: Vec3Mut = [0, 0, 1];
  private activeDistanceM = 18.5;
  private activeFovDeg = 46;
  private hasInitializedPosition = false;

  private get activeParams(): Record<CameraMode, ModeOrbitParams> {
    return this.stageKind === "LAUNCH" ? this.launchModeParams : this.lunarModeParams;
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
    const nextStageKind: "LUNAR" | "LAUNCH" = isLaunchStageSnapshot(snapshot) ? "LAUNCH" : "LUNAR";
    if (nextStageKind !== this.stageKind) {
      this.stageKind = nextStageKind;
      // Snap cleanly when switching between Saturn V (110.6 m) and LM-5 Eagle (7 m)
      this.hasInitializedPosition = false;
    }

    if (this.stageKind === "LAUNCH") {
      this.updateLaunch(snapshot, dtSec);
      return;
    }

    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 12];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const p = this.lunarModeParams[this.mode];

    let desiredPos: Vec3Mut;
    let desiredTarget: Vec3Mut;
    let desiredUp: Vec3Mut = [0, 0, 1];
    let desiredFovDeg = p.fovDeg;

    switch (this.mode) {
      case "CHASE_ORBIT": {
        desiredTarget = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const cosEl = Math.cos(p.elevationRad);
        const offset: Vec3 = [
          Math.cos(p.azimuthRad) * cosEl * p.distanceM,
          Math.sin(p.azimuthRad) * cosEl * p.distanceM,
          Math.sin(p.elevationRad) * p.distanceM,
        ];
        desiredPos = vec3Add(desiredTarget, offset);
        // Keep chase camera slightly above local lunar surface
        const floorZ = this.sampleSurfaceZ(desiredPos[0], desiredPos[1]) + 0.8;
        if (desiredPos[2] < floorZ) {
          desiredPos[2] = floorZ;
        }
        break;
      }

      case "COCKPIT_LPD": {
        // Mounted at Commander's triangular port window in LM Body frame
        const eyeBody = LM_GEOMETRY_CONSTANTS.commanderEyeBodyM;
        const structOrigin = snapshot
          ? lmStructuralOriginEnu(vehiclePos, attitude, snapshot.vehicle.mass.cgBodyM)
          : vehiclePos;
        desiredPos = bodyPointToWorldEnu(eyeBody, structOrigin, attitude);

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
        // Compute realistic slant distance along the LPD sightline to the lunar surface
        // instead of a hardcoded 120 m, so cockpit scale readouts reflect real ground range.
        const altM = snapshot ? Math.max(2, snapshot.vehicle.altitudeM) : 120;
        const downComponent = -dirEnu[2];
        const lpdSlantM =
          downComponent > 0.08
            ? clamp(altM / downComponent, 8, 120_000)
            : clamp(altM * 8, 40, 120_000);
        desiredTarget = vec3Add(desiredPos, vec3Scale(dirEnu, lpdSlantM));

        // Align cockpit camera up with LM Body +Z so horizon rolls authentically with Eagle
        const bodyUpEnu = vec3Normalize(quatRotateVec3(attitude, [0, 0, 1]));
        desiredUp = bodyUpEnu;
        desiredFovDeg = p.fovDeg;
        break;
      }

      case "SURFACE_TRACK": {
        const site = this.terrainMeta.actualTranquilityBaseEnuM;
        const obsX = site[0] + Math.cos(p.azimuthRad) * p.distanceM;
        const obsY = site[1] + Math.sin(p.azimuthRad) * p.distanceM;
        const groundZ = evaluateTerrainElevationM(obsX, obsY, this.terrainMeta);
        const eyeHeight = 2.2 + Math.sin(p.elevationRad) * p.distanceM * 0.45;
        desiredPos = [obsX, obsY, groundZ + eyeHeight];
        desiredTarget = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];

        // Smooth telephoto zoom when Eagle is still high uprange, widening near landing
        const slantDist = vec3Length(vec3Sub(desiredTarget, desiredPos));
        const teleT = clamp((slantDist - 40) / 1400, 0, 1);
        desiredFovDeg = clamp(44 - teleT * 18, 24, 48);
        break;
      }

      case "RADAR_BEAM": {
        // Compute midpoint between LM and locked radar ground footprints
        let groundFocus: Vec3Mut = [
          vehiclePos[0],
          vehiclePos[1],
          this.sampleSurfaceZ(vehiclePos[0], vehiclePos[1]),
        ];

        if (snapshot) {
          const hits: Vec3[] = [];
          for (const beam of snapshot.vehicle.radar.beams) {
            if (beam.locked && beam.hitPointEnu) {
              hits.push(beam.hitPointEnu);
            }
          }
          if (hits.length > 0) {
            let sx = 0;
            let sy = 0;
            let sz = 0;
            for (const h of hits) {
              sx += h[0];
              sy += h[1];
              sz += h[2];
            }
            groundFocus = [sx / hits.length, sy / hits.length, sz / hits.length];
          }
        }

        // Bias focus slightly toward LM so spacecraft detail stays crisp alongside all 4 beams
        desiredTarget = vec3Lerp(vehiclePos, groundFocus, 0.36);
        const span = Math.max(12, vec3Length(vec3Sub(vehiclePos, groundFocus)));
        const autoDist = clamp(span * 1.35 * p.distanceM, 18, 6500);
        const cosEl = Math.cos(p.elevationRad);
        const offset: Vec3 = [
          Math.cos(p.azimuthRad) * cosEl * autoDist,
          Math.sin(p.azimuthRad) * cosEl * autoDist,
          Math.sin(p.elevationRad) * autoDist,
        ];
        desiredPos = vec3Add(desiredTarget, offset);
        const floorZ = this.sampleSurfaceZ(desiredPos[0], desiredPos[1]) + 1.5;
        if (desiredPos[2] < floorZ) {
          desiredPos[2] = floorZ;
        }
        break;
      }

      case "FREE_ORBIT": {
        // Wide corridor overview framing LM + smooth blend toward Tranquility Base on approach
        const site = this.terrainMeta.actualTranquilityBaseEnuM;
        const distToSite = vec3Length(vec3Sub(vehiclePos, site));
        const blendToSite = 0.35 * clamp((1600 - distToSite) / 600, 0, 1);
        desiredTarget = vec3Lerp(vehiclePos, site, blendToSite);

        const cosEl = Math.cos(p.elevationRad);
        const offset: Vec3 = [
          Math.cos(p.azimuthRad) * cosEl * p.distanceM,
          Math.sin(p.azimuthRad) * cosEl * p.distanceM,
          Math.sin(p.elevationRad) * p.distanceM,
        ];
        desiredPos = vec3Add(desiredTarget, offset);
        const floorZ = this.sampleSurfaceZ(desiredPos[0], desiredPos[1]) + 3.0;
        if (desiredPos[2] < floorZ) {
          desiredPos[2] = floorZ;
        }
        break;
      }
    }

    // Rigid attachment in COCKPIT_LPD; zero translational world-space lag in exterior views
    // (lock targetEnuM to desiredTarget and damp only the camera-relative offset / observer pos)
    const desiredOffset = vec3Sub(desiredPos, desiredTarget);
    const shouldSnap = !this.hasInitializedPosition || this.mode === "COCKPIT_LPD";
    if (shouldSnap) {
      this.targetEnuM = desiredTarget;
      this.offsetEnuM = desiredOffset;
      this.positionEnuM = desiredPos;
      this.upEnu = desiredUp;
      this.activeFovDeg = desiredFovDeg;
      this.hasInitializedPosition = true;
    } else {
      const safeDt = clamp(dtSec, 0.001, 0.1);
      const alpha = 1 - Math.exp(-10 * safeDt);
      this.targetEnuM = desiredTarget;
      if (this.mode === "SURFACE_TRACK") {
        // Stationary ground observer near Tranquility Base: damp observer position smoothly,
        // while keeping look-at target locked onto the moving LM with zero lag.
        this.positionEnuM = vec3Lerp(this.positionEnuM, desiredPos, alpha);
        this.offsetEnuM = vec3Sub(this.positionEnuM, this.targetEnuM);
      } else {
        // Vehicle-following modes (CHASE_ORBIT, RADAR_BEAM, FREE_ORBIT): damp only the
        // relative offset so Eagle stays centered even at 1,700 m/s braking velocity.
        this.offsetEnuM = vec3Lerp(this.offsetEnuM, desiredOffset, alpha);
        const nextPos = vec3Add(this.targetEnuM, this.offsetEnuM);
        const floorPad = this.mode === "FREE_ORBIT" ? 3.0 : this.mode === "RADAR_BEAM" ? 1.5 : 0.8;
        const floorZ = this.sampleSurfaceZ(nextPos[0], nextPos[1]) + floorPad;
        if (nextPos[2] < floorZ) {
          nextPos[2] = floorZ;
        }
        this.positionEnuM = nextPos;
      }
      this.upEnu = vec3Normalize(vec3Lerp(this.upEnu, desiredUp, alpha));
      this.activeFovDeg = this.activeFovDeg + (desiredFovDeg - this.activeFovDeg) * alpha;
    }

    this.activeDistanceM = Math.max(0.1, vec3Length(vec3Sub(this.targetEnuM, this.positionEnuM)));
  }

  /** Launch-stage camera framing scaled for the 110.6 m Saturn V stack & curved Earth orbit. */
  private updateLaunch(snapshot: ObservatorySnapshot | null, dtSec: number): void {
    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 42];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const p = this.launchModeParams[this.mode];
    const localUp = evaluateEarthLocalUpEnu(vehiclePos);

    let desiredPos: Vec3Mut;
    let desiredTarget: Vec3Mut;
    let desiredUp: Vec3Mut = localUp;
    let desiredFovDeg = p.fovDeg;

    switch (this.mode) {
      case "CHASE_ORBIT": {
        desiredTarget = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const offset = computeLocalTangentOrbitOffset(
          p.azimuthRad,
          p.elevationRad,
          p.distanceM,
          localUp
        );
        desiredPos = clampAboveEarthSurface(vec3Add(desiredTarget, offset), 3.0);
        break;
      }

      case "COCKPIT_LPD": {
        // Apollo Command Module window looking outward/downrange
        const eyeBody = SATURN_V_RENDER_CONSTANTS.cmWindowEyeBodyM;
        const structOrigin: Vec3 = snapshot
          ? lmStructuralOriginEnu(vehiclePos, attitude, snapshot.vehicle.mass.cgBodyM)
          : [vehiclePos[0], vehiclePos[1], vehiclePos[2] - 42];
        desiredPos = bodyPointToWorldEnu(eyeBody, structOrigin, attitude);

        // Base CM window view looks forward-up (+X/+Z) with crew head-look offsets
        const basePitchRad = 0.58 + p.elevationRad;
        const lookYawRad = 0.16 + p.azimuthRad;
        const dirBody: Vec3 = [
          Math.cos(basePitchRad) * Math.cos(lookYawRad),
          Math.cos(basePitchRad) * Math.sin(lookYawRad),
          Math.sin(basePitchRad),
        ];
        const dirEnu = vec3Normalize(quatRotateVec3(attitude, dirBody));
        desiredTarget = vec3Add(desiredPos, vec3Scale(dirEnu, 2_000));
        // Align CM cockpit up with Saturn V centerline (+Z) so roll program rotates horizon
        desiredUp = vec3Normalize(quatRotateVec3(attitude, [0, 0, 1]));
        desiredFovDeg = p.fovDeg;
        break;
      }

      case "SURFACE_TRACK": {
        // LC-39A press / viewing stand ~340 m away tracking the climbing Saturn V
        const obsX = Math.cos(p.azimuthRad) * p.distanceM;
        const obsY = Math.sin(p.azimuthRad) * p.distanceM;
        const groundZ = earthCurvatureDropM(obsX, obsY) + KSC_GROUND_LEVEL_Z_M;
        const eyeHeight = 6.0 + Math.sin(p.elevationRad) * p.distanceM * 0.35;
        desiredPos = [obsX, obsY, groundZ + eyeHeight];
        desiredTarget = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        desiredUp = [0, 0, 1];

        const slantDist = vec3Length(vec3Sub(desiredTarget, desiredPos));
        const teleT = clamp((slantDist - 350) / 18_000, 0, 1);
        desiredFovDeg = clamp(44 - teleT * 26, 16, 46);
        break;
      }

      case "RADAR_BEAM": {
        // Oblique ascent corridor view framing Saturn V + full exhaust plume + Earth horizon
        desiredTarget = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const offset = computeLocalTangentOrbitOffset(
          p.azimuthRad,
          p.elevationRad,
          p.distanceM,
          localUp
        );
        desiredPos = clampAboveEarthSurface(vec3Add(desiredTarget, offset), 4.0);
        break;
      }

      case "FREE_ORBIT": {
        // Wide orbital overview smoothly framing Saturn V, Florida coastline, curved Earth & arc
        desiredTarget = [vehiclePos[0], vehiclePos[1], vehiclePos[2]];
        const offset = computeLocalTangentOrbitOffset(
          p.azimuthRad,
          p.elevationRad,
          p.distanceM,
          localUp
        );
        desiredPos = clampAboveEarthSurface(vec3Add(desiredTarget, offset), 8.0);
        break;
      }
    }

    const desiredOffset = vec3Sub(desiredPos, desiredTarget);
    const shouldSnap = !this.hasInitializedPosition || this.mode === "COCKPIT_LPD";
    if (shouldSnap) {
      this.targetEnuM = desiredTarget;
      this.offsetEnuM = desiredOffset;
      this.positionEnuM = desiredPos;
      this.upEnu = desiredUp;
      this.activeFovDeg = desiredFovDeg;
      this.hasInitializedPosition = true;
    } else {
      const safeDt = clamp(dtSec, 0.001, 0.1);
      const alpha = 1 - Math.exp(-10 * safeDt);
      this.targetEnuM = desiredTarget;
      if (this.mode === "SURFACE_TRACK") {
        this.positionEnuM = vec3Lerp(this.positionEnuM, desiredPos, alpha);
        this.offsetEnuM = vec3Sub(this.positionEnuM, this.targetEnuM);
      } else {
        this.offsetEnuM = vec3Lerp(this.offsetEnuM, desiredOffset, alpha);
        const floorPad = this.mode === "FREE_ORBIT" ? 8.0 : 3.0;
        this.positionEnuM = clampAboveEarthSurface(
          vec3Add(this.targetEnuM, this.offsetEnuM),
          floorPad
        );
      }
      this.upEnu = vec3Normalize(vec3Lerp(this.upEnu, desiredUp, alpha));
      this.activeFovDeg = this.activeFovDeg + (desiredFovDeg - this.activeFovDeg) * alpha;
    }

    this.activeDistanceM = Math.max(0.1, vec3Length(vec3Sub(this.targetEnuM, this.positionEnuM)));
  }

  /** Current camera up vector in Local ENU frame. */
  getViewUpEnu(): Vec3 {
    return [this.upEnu[0], this.upEnu[1], this.upEnu[2]];
  }

  /**
   * Compute optimal perspective `[near, far]` clip planes (meters) for maximum
   * depth-buffer precision in the active mode without clipping either the vehicle
   * window frame or the curved lunar / Earth horizon.
   */
  computeNearFar(): [number, number] {
    if (this.stageKind === "LAUNCH") {
      if (this.mode === "COCKPIT_LPD") {
        return [0.25, 4_500_000];
      }
      if (this.mode === "SURFACE_TRACK") {
        return [2.0, Math.max(4_500_000, this.activeDistanceM * 25)];
      }
      const near = clamp(this.activeDistanceM * 0.015, 1.0, 1_500);
      const far = Math.max(4_500_000, this.activeDistanceM * 25);
      return [near, far];
    }
    if (this.mode === "COCKPIT_LPD") {
      return [0.18, 450_000];
    }
    const near = clamp(this.activeDistanceM * 0.02, 0.35, 120);
    const far = Math.max(600_000, this.activeDistanceM * 25);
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

  private sampleSurfaceZ(x: number, y: number): number {
    return evaluatePlanetaryElevationM(x, y, this.terrainMeta);
  }
}
