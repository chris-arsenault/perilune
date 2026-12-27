/**
 * Dynamic per-frame telemetry & vector overlay builder (pure TypeScript).
 *
 * All world-space vertices subtract `cameraPosEnuM` in float64 BEFORE writing
 * to the `LineSegmentBatch` float32 buffer, guaranteeing zero jitter across the
 * full 480 km Apollo 11 powered descent corridor.
 */

import {
  DEG_TO_RAD,
  type CameraMode,
  type ObservatorySnapshot,
  type RenderOverlayFlags,
  type TerrainPatchMeta,
  type Vec3,
} from "../contracts";
import {
  appendEarthAtmosphericHorizonAndBands,
  evaluateEarthLocalUpEnu,
} from "./geometry/kscPadGeometry";
import {
  LM_GEOMETRY_CONSTANTS,
  computeGimbaledExhaustDirBody,
  computeGimbaledNozzleExitBodyM,
} from "./geometry/lmGeometry";
import {
  SATURN_V_RENDER_CONSTANTS,
  applySaturnVGimbalRotation,
  pushSaturnVPlumes,
} from "./geometry/saturnVGeometry";
import { appendLunarHorizonLimb } from "./geometry/terrainGeometry";
import { LineSegmentBatch } from "./lineBuffer";
import {
  bodyPointToCamRel,
  clamp,
  lmStructuralOriginEnu,
  quatRotateVec3,
  vec3Add,
  vec3Cross,
  vec3Length,
  vec3Normalize,
  vec3Scale,
  vec3Sub,
  worldToCameraRelative,
  type Vec3Mut,
} from "./math";
import { PALETTE, withAlpha, type Rgba } from "./palette";

/** True when `snapshot` represents the Apollo 11 Saturn V Launch stage (`LAUNCH_TLI`). */
export function isLaunchStageSnapshot(snapshot: ObservatorySnapshot | null | undefined): boolean {
  if (!snapshot) {
    return false;
  }
  return snapshot.stage?.id === "LAUNCH_TLI" || snapshot.launch !== undefined;
}

/** Default overlay toggle state (all signature Chimera overlays enabled). */
export function createDefaultOverlayFlags(): RenderOverlayFlags {
  return {
    terrainContours: true,
    craterLabels: true,
    radarBeams: true,
    velocityVectors: true,
    thrustAndRcsPlumes: true,
    trajectoryRibbon: true,
    predictedPath: true,
    lpdReticle: true,
    contactProbes: true,
    starfield: true,
    bloomGlow: true,
  };
}

/**
 * Launch-stage dynamic overlays in `EARTH_KSC_ENU` camera-relative coordinates:
 *   - Curved Earth atmospheric horizon limb + 12/50/100/185.2 km boundary arcs
 *   - Saturn V ambient-pressure expanding F-1/J-2 plumes + Max-Q Mach shock cone
 *   - Saturn V scale CG triad, velocity, thrust, and radial-Earth gravity vectors
 *   - Historical ascent flight path ribbon + predicted orbital insertion arc
 *   - Command Module window pitch/horizon reticle in `COCKPIT_LPD` mode
 */
function buildLaunchDynamicOverlays(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosEnuM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  nowMs: number
): void {
  const { vehicle, klumpp, launch } = snapshot;
  const vPos = vehicle.positionEnuM;
  const att = vehicle.attitude;
  const structPos = lmStructuralOriginEnu(vPos, att, vehicle.mass.cgBodyM);

  // 1. Curved Earth horizon limb glow + 12/50/100/185.2 km atmospheric & orbit arcs
  if (overlays.terrainContours) {
    appendEarthAtmosphericHorizonAndBands(batch, vPos, cameraPosEnuM);
  }

  // 2. Saturn V engine plumes (ambient-pressure expanding) + Max-Q Mach shock cone
  if (overlays.thrustAndRcsPlumes) {
    pushSaturnVPlumes(plumeBatch, snapshot, cameraPosEnuM, nowMs);
  }

  // 3. Physics & guidance vectors anchored at live Saturn V CG (scaled for 110.6 m stack)
  if (overlays.velocityVectors && cameraMode !== "COCKPIT_LPD") {
    const cgRel = worldToCameraRelative(vPos, cameraPosEnuM);
    const cgR = 3.2;
    batch.pushSegment(
      [cgRel[0] - cgR, cgRel[1], cgRel[2]],
      [cgRel[0] + cgR, cgRel[1], cgRel[2]],
      PALETTE.vecCgMarker,
      1.7,
      0.45
    );
    batch.pushSegment(
      [cgRel[0], cgRel[1] - cgR, cgRel[2]],
      [cgRel[0], cgRel[1] + cgR, cgRel[2]],
      PALETTE.vecCgMarker,
      1.7,
      0.45
    );
    batch.pushSegment(
      [cgRel[0], cgRel[1], cgRel[2] - cgR],
      [cgRel[0], cgRel[1], cgRel[2] + cgR],
      PALETTE.vecCgMarker,
      1.7,
      0.45
    );
    batch.pushCircle(cgRel, [1, 0, 0], [0, 1, 0], cgR * 0.75, 14, PALETTE.vecCgMarker, 1.3, 0.35);

    // 3a. Velocity vector (cyan #38e8ff) — smooth log scaling up to 7,800 m/s orbital speed
    const speed = vec3Length(vehicle.velocityEnuMps);
    if (speed > 0.5) {
      const velDir = vec3Scale(vehicle.velocityEnuMps, 1 / speed);
      const visLen = clamp(18 + 11 * Math.log1p(speed), 18, 120);
      batch.pushArrow(
        cgRel,
        vec3Add(cgRel, vec3Scale(velDir, visLen)),
        PALETTE.vecVelocity,
        2.2,
        0.55
      );
    }

    // 3b. Commanded guidance acceleration / thrust vector (violet #a78bfa)
    const cmdAccelMag = vec3Length(klumpp.commandedAccelEnuMps2);
    if (cmdAccelMag > 0.2) {
      const accDir = vec3Scale(klumpp.commandedAccelEnuMps2, 1 / cmdAccelMag);
      const visLen = clamp(22 + cmdAccelMag * 1.8, 22, 95);
      batch.pushArrow(
        cgRel,
        vec3Add(cgRel, vec3Scale(accDir, visLen)),
        PALETTE.vecCommandedThrust,
        2.1,
        0.55
      );
    }

    // 3c. Local radial gravity vector pointing cleanly toward Earth center
    const localUp = evaluateEarthLocalUpEnu(vPos);
    batch.pushArrow(cgRel, vec3Add(cgRel, vec3Scale(localUp, -38)), PALETTE.vecGravity, 1.6, 0);

    // 3d. Live Saturn V gimbaled thrust axis through CG
    if (launch && launch.enginesActive > 0 && launch.engineThrustN > 1_000) {
      const thrustDirBody = vec3Normalize(
        applySaturnVGimbalRotation([0, 0, 1], launch.gimbalPitchRad, launch.gimbalYawRad)
      );
      const thrustAxisEnu = vec3Normalize(quatRotateVec3(att, thrustDirBody));
      batch.pushDashedPolyline(
        [cgRel, vec3Add(cgRel, vec3Scale(thrustAxisEnu, 68))],
        launch.activeStage === 1 ? PALETTE.f1PlumeInner : PALETTE.j2PlumeInner,
        1.45,
        0.48,
        4.0,
        2.8
      );
    }
  }

  // 4. Historical ascent flight path ribbon
  if (overlays.trajectoryRibbon && snapshot.trajectoryHistoryEnuM.length >= 2) {
    const pts = snapshot.trajectoryHistoryEnuM;
    const count = pts.length;
    let prevRel = worldToCameraRelative(pts[0], cameraPosEnuM);
    for (let i = 1; i < count; i++) {
      const curRel = worldToCameraRelative(pts[i], cameraPosEnuM);
      const t = i / (count - 1);
      const col: Rgba = [
        PALETTE.trajHistoryStart[0] * (1 - t) + PALETTE.trajHistoryEnd[0] * t,
        PALETTE.trajHistoryStart[1] * (1 - t) + PALETTE.trajHistoryEnd[1] * t,
        PALETTE.trajHistoryStart[2] * (1 - t) + PALETTE.trajHistoryEnd[2] * t,
        PALETTE.trajHistoryStart[3] * (1 - t) + PALETTE.trajHistoryEnd[3] * t,
      ];
      batch.pushSegment(prevRel, curRel, col, 1.2 + 0.7 * t, t > 0.78 ? 0.25 : 0);
      prevRel = curRel;
    }
    const liveRel = worldToCameraRelative(vPos, cameraPosEnuM);
    batch.pushSegment(prevRel, liveRel, PALETTE.trajHistoryEnd, 1.85, 0.3);
  }

  // 5. Forward predicted orbital / ascent arc
  if (overlays.predictedPath && snapshot.predictedTrajectoryEnuM.length >= 2) {
    const predRel: Vec3[] = snapshot.predictedTrajectoryEnuM.map((p) =>
      worldToCameraRelative(p, cameraPosEnuM)
    );
    let totalArcLen = 0;
    for (let i = 1; i < predRel.length; i++) {
      totalArcLen += vec3Length(vec3Sub(predRel[i], predRel[i - 1]));
    }
    const dashLen = clamp(totalArcLen * 0.018, 12, 12_000);
    batch.pushDashedPolyline(predRel, PALETTE.trajPredicted, 1.65, 0.52, dashLen, dashLen * 0.6);
  }

  // 6. Command Module window COAS / pitch reticle in `COCKPIT_LPD` mode
  if (overlays.lpdReticle && cameraMode === "COCKPIT_LPD") {
    const eyeBody = SATURN_V_RENDER_CONSTANTS.cmWindowEyeBodyM;
    const lookAxisBody = vec3Normalize([0.82, 0.14, 0.56]);
    const rightBody = vec3Normalize(vec3Cross(lookAxisBody, [0, 0, 1]));
    const upBody = vec3Cross(rightBody, lookAxisBody);
    const reticleDist = 0.72;

    const centerBody = vec3Add(eyeBody, vec3Scale(lookAxisBody, reticleDist));
    const centerRel = bodyPointToCamRel(centerBody, structPos, att, cameraPosEnuM);
    const uEnu = vec3Normalize(quatRotateVec3(att, rightBody));
    const vEnu = vec3Normalize(quatRotateVec3(att, upBody));

    batch.pushCircle(centerRel, uEnu, vEnu, 0.045, 16, PALETTE.lpdScale, 1.3, 0.45);
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(uEnu, -0.09)),
      vec3Add(centerRel, vec3Scale(uEnu, -0.025)),
      PALETTE.lpdScale,
      1.35,
      0.45
    );
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(uEnu, 0.025)),
      vec3Add(centerRel, vec3Scale(uEnu, 0.09)),
      PALETTE.lpdScale,
      1.35,
      0.45
    );
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(vEnu, -0.09)),
      vec3Add(centerRel, vec3Scale(vEnu, -0.025)),
      PALETTE.lpdScale,
      1.35,
      0.45
    );
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(vEnu, 0.025)),
      vec3Add(centerRel, vec3Scale(vEnu, 0.09)),
      PALETTE.lpdScale,
      1.35,
      0.45
    );
  }
}

/**
 * Populate `batch` (standard crisp/occluded world overlays) and `plumeBatch`
 * (additive HDR-emissive propulsion plumes) in camera-relative ENU coordinates.
 */
export function buildDynamicOverlays(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosEnuM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  _terrainMeta: TerrainPatchMeta,
  nowMs: number
): void {
  if (isLaunchStageSnapshot(snapshot)) {
    buildLaunchDynamicOverlays(
      batch,
      plumeBatch,
      snapshot,
      cameraPosEnuM,
      cameraMode,
      overlays,
      nowMs
    );
    return;
  }

  const { vehicle, klumpp } = snapshot;
  const vPos = vehicle.positionEnuM;
  const att = vehicle.attitude;
  const structPos = lmStructuralOriginEnu(vPos, att, vehicle.mass.cgBodyM);
  const timeSec = nowMs * 0.001;

  // =========================================================================
  // 1. CURVED LUNAR HORIZON LIMB GLOW (SCULPTED REGIONAL TERRAIN IS GPU-CACHED)
  // =========================================================================
  if (overlays.terrainContours) {
    appendLunarHorizonLimb(batch, cameraPosEnuM);
  }

  // =========================================================================
  // 2. DPS EXHAUST PLUME & 16 RCS JET PLUMES (ADDITIVE HDR BLOOM)
  // =========================================================================
  if (overlays.thrustAndRcsPlumes) {
    // 2a. TRW LMDE Descent Engine vacuum expansion plume
    const plumeIntensity = clamp(vehicle.dps.exhaustPlumeFactor, 0, 1);
    if (vehicle.dps.ignited && plumeIntensity > 0.01) {
      const nozzleExitBody = computeGimbaledNozzleExitBodyM(
        vehicle.dps.gimbalPitchRad,
        vehicle.dps.gimbalRollRad
      );
      const exhaustDirBody = computeGimbaledExhaustDirBody(
        vehicle.dps.gimbalPitchRad,
        vehicle.dps.gimbalRollRad
      );
      const nozzleExitRel = bodyPointToCamRel(nozzleExitBody, structPos, att, cameraPosEnuM);
      const exhaustDirEnu = vec3Normalize(quatRotateVec3(att, exhaustDirBody));

      const ref: Vec3 = Math.abs(exhaustDirEnu[2]) < 0.85 ? [0, 0, 1] : [1, 0, 0];
      const u = vec3Normalize(vec3Cross(exhaustDirEnu, ref));
      const v = vec3Cross(exhaustDirEnu, u);

      const pulse = 1 + 0.04 * Math.sin(timeSec * 38) + 0.025 * Math.cos(timeSec * 61);
      const maxLen = (3.6 + 11.5 * plumeIntensity) * pulse;
      const exitR = LM_GEOMETRY_CONSTANTS.nozzleExitRadiusM * 0.94;

      // Multi-ring vacuum expansion plume envelope + white-hot Mach diamond core
      const ringFracs = [0.06, 0.22, 0.44, 0.7, 1.0];
      const prevRingOuter: Vec3Mut[] = [];
      const ribs = 10;

      for (let rIdx = 0; rIdx < ringFracs.length; rIdx++) {
        const f = ringFracs[rIdx];
        const dist = f * maxLen;
        const center = vec3Add(nozzleExitRel, vec3Scale(exhaustDirEnu, dist));

        // Vacuum bell expands wide smoothly
        const outerR = exitR * (1 + 1.45 * Math.pow(f, 0.85));
        const alphaOuter = clamp((1 - f * 0.72) * (0.4 + 0.6 * plumeIntensity), 0.1, 0.95);
        const outerCol =
          rIdx <= 1
            ? withAlpha(PALETTE.dpsPlumeInner, alphaOuter)
            : withAlpha(PALETTE.dpsPlumeOuter, alphaOuter);
        const glowOuter = (1 - f * 0.45) * (0.55 + 0.45 * plumeIntensity);

        plumeBatch.pushCircle(center, u, v, outerR, 18, outerCol, 1.8 - f * 0.5, glowOuter);

        // Inner white-hot Mach-diamond core rings
        if (f <= 0.72) {
          const machWave = 0.7 + 0.3 * Math.abs(Math.sin(f * Math.PI * 2.5 - timeSec * 12));
          const coreR = exitR * (0.58 - 0.38 * f) * machWave;
          const coreCol = withAlpha(PALETTE.dpsPlumeCore, clamp(1 - f * 0.85, 0.2, 0.98));
          plumeBatch.pushCircle(center, u, v, Math.max(0.08, coreR), 14, coreCol, 1.9, 1.0);
        }

        // Meridional expansion rays connecting rings cleanly
        const curRing: Vec3Mut[] = [];
        for (let k = 0; k < ribs; k++) {
          const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.35;
          const c = Math.cos(ang) * outerR;
          const s = Math.sin(ang) * outerR;
          curRing.push([
            center[0] + u[0] * c + v[0] * s,
            center[1] + u[1] * c + v[1] * s,
            center[2] + u[2] * c + v[2] * s,
          ]);
        }
        if (rIdx === 0) {
          for (let k = 0; k < ribs; k++) {
            const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.35;
            const c = Math.cos(ang) * exitR;
            const s = Math.sin(ang) * exitR;
            const rootPt: Vec3 = [
              nozzleExitRel[0] + u[0] * c + v[0] * s,
              nozzleExitRel[1] + u[1] * c + v[1] * s,
              nozzleExitRel[2] + u[2] * c + v[2] * s,
            ];
            plumeBatch.pushSegment(rootPt, curRing[k], outerCol, 1.45, glowOuter);
          }
        } else {
          for (let k = 0; k < ribs; k++) {
            plumeBatch.pushSegment(prevRingOuter[k], curRing[k], outerCol, 1.2, glowOuter * 0.85);
          }
        }
        prevRingOuter.length = 0;
        for (const pt of curRing) {
          prevRingOuter.push(pt);
        }
      }

      // Bright core spine needle
      const coreTip = vec3Add(nozzleExitRel, vec3Scale(exhaustDirEnu, maxLen * 0.72));
      plumeBatch.pushSegment(nozzleExitRel, coreTip, PALETTE.dpsPlumeCore, 2.5, 1.0);
    }

    // 2b. 16 RCS Jet firing plumes
    for (const jet of vehicle.rcsJets) {
      const intensity = jet.firing ? Math.max(0.75, jet.dutyCycle) : jet.dutyCycle;
      if (intensity <= 0.03) {
        continue;
      }
      const rootRel = bodyPointToCamRel(jet.positionBodyM, structPos, att, cameraPosEnuM);
      // Exhaust shoots OPPOSITE to the force exerted on the spacecraft
      const exhaustBody: Vec3 = [-jet.forceDirBody[0], -jet.forceDirBody[1], -jet.forceDirBody[2]];
      const exhaustDir = vec3Normalize(quatRotateVec3(att, exhaustBody));

      const jitter = 0.9 + 0.14 * Math.sin(timeSec * 68 + jet.quad * 1.7);
      const len = (1.1 + 1.85 * intensity) * jitter;
      const tip = vec3Add(rootRel, vec3Scale(exhaustDir, len));

      // Central hot needle
      plumeBatch.pushSegment(
        rootRel,
        tip,
        withAlpha(PALETTE.rcsPlumeCore, clamp(intensity * 1.1, 0.25, 1)),
        2.1,
        0.95 * intensity
      );

      // Nested chevron expansion rays
      const ref: Vec3 = Math.abs(exhaustDir[2]) < 0.8 ? [0, 0, 1] : [1, 0, 0];
      const u = vec3Normalize(vec3Cross(exhaustDir, ref));
      const v = vec3Cross(exhaustDir, u);
      const midCenter = vec3Add(rootRel, vec3Scale(exhaustDir, len * 0.68));
      const coneR = 0.22 * (0.6 + 0.5 * intensity);
      const outerCol = withAlpha(PALETTE.rcsPlumeOuter, clamp(intensity * 0.85, 0.2, 0.9));

      const dirs: Vec3[] = [
        vec3Scale(u, coneR),
        vec3Scale(u, -coneR),
        vec3Scale(v, coneR),
        vec3Scale(v, -coneR),
      ];
      for (const d of dirs) {
        plumeBatch.pushSegment(rootRel, vec3Add(midCenter, d), outerCol, 1.15, 0.75 * intensity);
      }
      plumeBatch.pushCircle(midCenter, u, v, coneR, 8, outerCol, 1.0, 0.65 * intensity);
    }
  }

  // =========================================================================
  // 3. 4-BEAM LANDING RADAR (EMERALD RANGE + ELECTRIC TEAL DOPPLER + LOCK RINGS)
  // =========================================================================
  if (overlays.radarBeams && vehicle.radar.powered) {
    const lrOriginRel = bodyPointToCamRel(
      LM_GEOMETRY_CONSTANTS.landingRadarMountBodyM,
      structPos,
      att,
      cameraPosEnuM
    );
    const pulseWave = 0.85 + 0.15 * Math.sin(timeSec * 5.2);

    for (const beam of vehicle.radar.beams) {
      const isRange = beam.kind === "range";
      const beamCol = isRange ? PALETTE.radarRange : PALETTE.radarDoppler;
      const beamGlow = isRange ? 0.72 : 0.56;

      if (beam.locked && beam.hitPointEnu) {
        const hitRel = worldToCameraRelative(beam.hitPointEnu, cameraPosEnuM);
        batch.pushSegment(lrOriginRel, hitRel, beamCol, isRange ? 1.85 : 1.45, beamGlow);

        // Animated surface lock reticle ring & crosshair at beam intersection
        const slant = beam.slantRangeM ?? vec3Length(vec3Sub(hitRel, lrOriginRel));
        const ringR = clamp(slant * 0.014, 1.2, 18.0);
        const surfPt: Vec3 = [hitRel[0], hitRel[1], hitRel[2] + 0.12];
        batch.pushCircle(surfPt, [1, 0, 0], [0, 1, 0], ringR, 18, beamCol, 1.55, beamGlow);
        batch.pushCircle(
          surfPt,
          [1, 0, 0],
          [0, 1, 0],
          ringR * (0.45 + 0.25 * pulseWave),
          14,
          withAlpha(beamCol, 0.7),
          1.15,
          beamGlow * 0.8
        );
        batch.pushHorizontalCrosshair(surfPt, ringR * 0.28, ringR * 1.35, beamCol, 1.2, beamGlow);
      } else {
        // Powered but unlocked: draw faint dashed search ray along beam direction
        const dir = vec3Normalize(beam.directionEnu, [0, 0, -1]);
        const endRel = vec3Add(lrOriginRel, vec3Scale(dir, 35));
        batch.pushDashedPolyline([lrOriginRel, endRel], PALETTE.radarSearch, 1.05, 0.15, 2.2, 2.2);
      }
    }
  }

  // =========================================================================
  // 4. PHYSICS & GUIDANCE VECTORS ANCHORED AT LIVE CG
  // =========================================================================
  if (overlays.velocityVectors && cameraMode !== "COCKPIT_LPD") {
    const cgRel = bodyPointToCamRel(vehicle.mass.cgBodyM, structPos, att, cameraPosEnuM);

    // Live CG marker diamond / 3-axis triad
    const cgR = 0.42;
    batch.pushSegment(
      [cgRel[0] - cgR, cgRel[1], cgRel[2]],
      [cgRel[0] + cgR, cgRel[1], cgRel[2]],
      PALETTE.vecCgMarker,
      1.6,
      0.4
    );
    batch.pushSegment(
      [cgRel[0], cgRel[1] - cgR, cgRel[2]],
      [cgRel[0], cgRel[1] + cgR, cgRel[2]],
      PALETTE.vecCgMarker,
      1.6,
      0.4
    );
    batch.pushSegment(
      [cgRel[0], cgRel[1], cgRel[2] - cgR],
      [cgRel[0], cgRel[1], cgRel[2] + cgR],
      PALETTE.vecCgMarker,
      1.6,
      0.4
    );
    batch.pushCircle(cgRel, [1, 0, 0], [0, 1, 0], cgR * 0.72, 12, PALETTE.vecCgMarker, 1.2, 0.35);

    // 4a. Velocity vector (cyan #38e8ff) — smooth log length scaling from 1 m/s to 1700 m/s
    const speed = vec3Length(vehicle.velocityEnuMps);
    if (speed > 0.15) {
      const velDir = vec3Scale(vehicle.velocityEnuMps, 1 / speed);
      const visLen = clamp(2.8 + 2.4 * Math.log1p(speed), 3.0, 22.0);
      batch.pushArrow(
        cgRel,
        vec3Add(cgRel, vec3Scale(velDir, visLen)),
        PALETTE.vecVelocity,
        2.1,
        0.5
      );
    }

    // 4b. Commanded Klumpp acceleration / thrust vector (violet #a78bfa)
    const cmdAccelMag = vec3Length(klumpp.commandedAccelEnuMps2);
    if (cmdAccelMag > 0.08) {
      const accDir = vec3Scale(klumpp.commandedAccelEnuMps2, 1 / cmdAccelMag);
      const visLen = clamp(3.2 + cmdAccelMag * 2.1, 3.5, 16.0);
      batch.pushArrow(
        cgRel,
        vec3Add(cgRel, vec3Scale(accDir, visLen)),
        PALETTE.vecCommandedThrust,
        2.0,
        0.55
      );
    }

    // 4c. Gravity vector (slate #64748b, pointing down along -Z ENU)
    batch.pushArrow(cgRel, [cgRel[0], cgRel[1], cgRel[2] - 6.5], PALETTE.vecGravity, 1.55, 0);

    // 4d. Live DPS gimbaled thrust axis line through CG
    if (vehicle.dps.ignited && vehicle.dps.throttleActual > 0.02) {
      const exhaustBody = computeGimbaledExhaustDirBody(
        vehicle.dps.gimbalPitchRad,
        vehicle.dps.gimbalRollRad
      );
      const thrustAxisEnu = vec3Normalize(
        quatRotateVec3(att, [-exhaustBody[0], -exhaustBody[1], -exhaustBody[2]])
      );
      batch.pushDashedPolyline(
        [cgRel, vec3Add(cgRel, vec3Scale(thrustAxisEnu, 9.5))],
        PALETTE.dpsPlumeInner,
        1.35,
        0.45,
        0.65,
        0.45
      );
    }
  }

  // =========================================================================
  // 5. HISTORICAL TRAJECTORY RIBBON
  // =========================================================================
  if (overlays.trajectoryRibbon && snapshot.trajectoryHistoryEnuM.length >= 2) {
    const pts = snapshot.trajectoryHistoryEnuM;
    const count = pts.length;
    let prevRel = worldToCameraRelative(pts[0], cameraPosEnuM);
    for (let i = 1; i < count; i++) {
      const curRel = worldToCameraRelative(pts[i], cameraPosEnuM);
      const t = i / (count - 1);
      const col: Rgba = [
        PALETTE.trajHistoryStart[0] * (1 - t) + PALETTE.trajHistoryEnd[0] * t,
        PALETTE.trajHistoryStart[1] * (1 - t) + PALETTE.trajHistoryEnd[1] * t,
        PALETTE.trajHistoryStart[2] * (1 - t) + PALETTE.trajHistoryEnd[2] * t,
        PALETTE.trajHistoryStart[3] * (1 - t) + PALETTE.trajHistoryEnd[3] * t,
      ];
      batch.pushSegment(prevRel, curRel, col, 1.1 + 0.65 * t, t > 0.8 ? 0.2 : 0);
      prevRel = curRel;
    }
    // Connect final recorded breadcrumb seamlessly to live vehicle position
    const liveRel = worldToCameraRelative(vPos, cameraPosEnuM);
    batch.pushSegment(prevRel, liveRel, PALETTE.trajHistoryEnd, 1.75, 0.25);
  }

  // =========================================================================
  // 6. FORWARD PREDICTED KLUMPP TRAJECTORY & LPD TARGET CROSSHAIR
  // =========================================================================
  if (overlays.predictedPath) {
    if (snapshot.predictedTrajectoryEnuM.length >= 2) {
      const predRel: Vec3[] = snapshot.predictedTrajectoryEnuM.map((p) =>
        worldToCameraRelative(p, cameraPosEnuM)
      );
      const totalSpan = vec3Length(vec3Sub(predRel[predRel.length - 1], predRel[0]));
      const dashLen = clamp(totalSpan * 0.018, 2.5, 450);
      batch.pushDashedPolyline(predRel, PALETTE.trajPredicted, 1.55, 0.48, dashLen, dashLen * 0.65);
    }

    // Active LPD landing target crosshair on lunar surface
    const lpdRel = worldToCameraRelative(klumpp.lpdTargetEnuM, cameraPosEnuM);
    const lpdSurf: Vec3 = [lpdRel[0], lpdRel[1], lpdRel[2] + 0.16];
    const targetPulse = 1 + 0.12 * Math.sin(timeSec * 4.5);
    batch.pushCircle(
      lpdSurf,
      [1, 0, 0],
      [0, 1, 0],
      6.5 * targetPulse,
      24,
      PALETTE.targetLpd,
      1.6,
      0.65
    );
    batch.pushCircle(
      lpdSurf,
      [1, 0, 0],
      [0, 1, 0],
      14,
      28,
      withAlpha(PALETTE.targetLpd, 0.65),
      1.1,
      0.35
    );
    batch.pushHorizontalCrosshair(lpdSurf, 2.5, 19, PALETTE.targetLpd, 1.4, 0.55);
  }

  // =========================================================================
  // 7. CONTACT PROBE / TOUCHDOWN GROUND-CONTACT RINGS
  // =========================================================================
  if (overlays.contactProbes) {
    for (const leg of vehicle.legs) {
      if (!leg.probeContact && !leg.footpadContact) {
        continue;
      }
      const comp = clamp(leg.strutCompressionM, 0, 0.85);
      const compressedPadBody: Vec3 = [
        leg.footpadBodyM[0],
        leg.footpadBodyM[1],
        leg.footpadBodyM[2] + comp,
      ];
      const padRel = bodyPointToCamRel(compressedPadBody, structPos, att, cameraPosEnuM);
      const groundOffset = clamp(leg.groundClearanceM, 0, 1.8);
      const ringCenter: Vec3 = [padRel[0], padRel[1], padRel[2] - groundOffset + 0.06];
      const ripple = 0.85 + 0.3 * ((timeSec * 1.4 + leg.id * 0.25) % 1);
      const col = PALETTE.lmProbeContact;
      batch.pushCircle(ringCenter, [1, 0, 0], [0, 1, 0], 0.9 * ripple, 18, col, 1.8, 0.9);
      batch.pushCircle(
        ringCenter,
        [1, 0, 0],
        [0, 1, 0],
        1.65 * ripple,
        20,
        withAlpha(col, 0.55),
        1.25,
        0.65
      );
    }
  }

  // =========================================================================
  // 8. COMMANDER WINDOW LPD RETICLE SCALE & SIGHTLINE
  // =========================================================================
  if (overlays.lpdReticle) {
    const eyeBody = LM_GEOMETRY_CONSTANTS.commanderEyeBodyM;
    const eyeRel = bodyPointToCamRel(eyeBody, structPos, att, cameraPosEnuM);

    // Subtle external sightline from Commander window to LPD landing target
    const lpdTargetRel = worldToCameraRelative(klumpp.lpdTargetEnuM, cameraPosEnuM);
    const sightDist = vec3Length(vec3Sub(lpdTargetRel, eyeRel));
    if (sightDist > 3 && sightDist < 25_000) {
      const dashLen = clamp(sightDist * 0.025, 1.5, 90);
      batch.pushDashedPolyline(
        [eyeRel, lpdTargetRel],
        PALETTE.lpdSightline,
        1.0,
        0.25,
        dashLen,
        dashLen * 0.9
      );
    }

    // Crisp etched window LPD degree scale (0..45 deg) visible in Commander window
    if (cameraMode === "COCKPIT_LPD") {
      const scaleDistM = 0.66; // Window glass plane in front of Commander eye
      const activeDeg = clamp(klumpp.lpdAngleDeg, 0, 45);
      const degMarks = [0, 5, 10, 15, 20, 25, 30, 35, 40, 45];

      let prevSpine: Vec3Mut | null = null;
      for (const deg of degMarks) {
        const rad = deg * DEG_TO_RAD;
        const dx = Math.cos(rad) * scaleDistM;
        const dz = -Math.sin(rad) * scaleDistM;
        const centerBody: Vec3 = [eyeBody[0] + dx, eyeBody[1], eyeBody[2] + dz];
        const centerRel = bodyPointToCamRel(centerBody, structPos, att, cameraPosEnuM);

        if (prevSpine) {
          batch.pushSegment(prevSpine, centerRel, withAlpha(PALETTE.lpdScale, 0.5), 1.0, 0.25);
        }
        prevSpine = centerRel;

        const isMajor = deg % 10 === 0;
        const halfW = isMajor ? 0.038 : 0.02;
        const tickL = bodyPointToCamRel(
          [centerBody[0], centerBody[1] + halfW, centerBody[2]],
          structPos,
          att,
          cameraPosEnuM
        );
        const tickR = bodyPointToCamRel(
          [centerBody[0], centerBody[1] - halfW, centerBody[2]],
          structPos,
          att,
          cameraPosEnuM
        );
        batch.pushSegment(tickL, tickR, PALETTE.lpdScale, isMajor ? 1.55 : 1.15, 0.45);
      }

      // Active LPD elevation diamond reticle at live `klumpp.lpdAngleDeg`
      const aRad = activeDeg * DEG_TO_RAD;
      const aCenterBody: Vec3 = [
        eyeBody[0] + Math.cos(aRad) * scaleDistM,
        eyeBody[1],
        eyeBody[2] - Math.sin(aRad) * scaleDistM,
      ];
      const dSize = 0.026;
      const diamondBody: Vec3[] = [
        [aCenterBody[0], aCenterBody[1] + dSize, aCenterBody[2]],
        [aCenterBody[0], aCenterBody[1], aCenterBody[2] + dSize],
        [aCenterBody[0], aCenterBody[1] - dSize, aCenterBody[2]],
        [aCenterBody[0], aCenterBody[1], aCenterBody[2] - dSize],
      ];
      const diamondRel = diamondBody.map((pt) =>
        bodyPointToCamRel(pt, structPos, att, cameraPosEnuM)
      );
      batch.pushPolyline(diamondRel, PALETTE.lpdActiveMark, 1.9, 0.85, true);
    }
  }
}
