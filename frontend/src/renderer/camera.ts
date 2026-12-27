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
  IDENTITY_QUAT,
  type CameraMode,
  type CameraState,
  type ObservatorySnapshot,
  type Quat,
  type TerrainPatchMeta,
  type Vec3,
} from "../contracts";
import { LM_GEOMETRY_CONSTANTS } from "./geometry/lmGeometry";
import {
  DEFAULT_TERRAIN_META,
  evaluatePlanetaryElevationM,
  evaluateTerrainElevationM,
} from "./geometry/terrainGeometry";
import {
  bodyPointToWorldEnu,
  clamp,
  lmStructuralOriginEnu,
  quatRotateVec3,
  vec3Add,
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

function createInitialModeParams(): Record<CameraMode, ModeOrbitParams> {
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

/**
 * Pure-TS camera controller computing exact float64 ENU camera state, up vector,
 * and adaptive depth clip planes across all 5 observatory modes.
 */
export class CameraController {
  private mode: CameraMode = "CHASE_ORBIT";
  private readonly modeParams: Record<CameraMode, ModeOrbitParams> = createInitialModeParams();
  private terrainMeta: TerrainPatchMeta = DEFAULT_TERRAIN_META;

  private positionEnuM: Vec3Mut = [12, -12, 16];
  private targetEnuM: Vec3Mut = [0, 0, 8];
  private offsetEnuM: Vec3Mut = [12, -12, 8];
  private upEnu: Vec3Mut = [0, 0, 1];
  private activeDistanceM = 18.5;
  private activeFovDeg = 46;
  private hasInitializedPosition = false;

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
    const p = this.modeParams[this.mode];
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
    const p = this.modeParams[this.mode];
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
    const vehiclePos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 12];
    const attitude: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const p = this.modeParams[this.mode];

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
        const floorZ = this.sampleSurfaceZ(desiredPos[0], desiredPos[1], snapshot) + 0.8;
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
          this.sampleSurfaceZ(vehiclePos[0], vehiclePos[1], snapshot),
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
        const floorZ = this.sampleSurfaceZ(desiredPos[0], desiredPos[1], snapshot) + 1.5;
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
        const floorZ = this.sampleSurfaceZ(desiredPos[0], desiredPos[1], snapshot) + 3.0;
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
        const floorZ = this.sampleSurfaceZ(nextPos[0], nextPos[1], snapshot) + floorPad;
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

  /** Current camera up vector in Local ENU frame. */
  getViewUpEnu(): Vec3 {
    return [this.upEnu[0], this.upEnu[1], this.upEnu[2]];
  }

  /**
   * Compute optimal perspective `[near, far]` clip planes (meters) for maximum
   * depth-buffer precision in the active mode without clipping either the LM
   * window frame or the curved lunar horizon.
   */
  computeNearFar(): [number, number] {
    if (this.mode === "COCKPIT_LPD") {
      return [0.18, 450_000];
    }
    const near = clamp(this.activeDistanceM * 0.02, 0.35, 120);
    const far = Math.max(600_000, this.activeDistanceM * 25);
    return [near, far];
  }

  /** Return immutable `CameraState` snapshot matching `src/contracts/renderer.ts`. */
  getCameraState(): CameraState {
    const p = this.modeParams[this.mode];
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

  private sampleSurfaceZ(x: number, y: number, snapshot: ObservatorySnapshot | null): number {
    const minX = this.terrainMeta.boundsMinEnuM[0];
    const maxX = this.terrainMeta.boundsMaxEnuM[0];
    const minY = this.terrainMeta.boundsMinEnuM[1];
    const maxY = this.terrainMeta.boundsMaxEnuM[1];
    if (x >= minX && x <= maxX && y >= minY && y <= maxY) {
      return evaluateTerrainElevationM(x, y, this.terrainMeta);
    }
    const planetaryZ = evaluatePlanetaryElevationM(x, y, this.terrainMeta);
    if (snapshot) {
      const dx = x - snapshot.vehicle.positionEnuM[0];
      const dy = y - snapshot.vehicle.positionEnuM[1];
      if (dx * dx + dy * dy < 2500 * 2500) {
        return Math.max(snapshot.vehicle.terrainElevationM, planetaryZ);
      }
    }
    return planetaryZ;
  }
}
