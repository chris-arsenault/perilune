/**
 * Procedural super-HD "Chimera" wireframe CAD geometry, watertight Pass 1
 * matte-void depth occluders, zero-allocation hypersonic plasma bow shock &
 * ionized wake, Earth Landing System (ELS) drogue & 25.4 m Ringsail main
 * parachutes, and Pacific Ocean Recovery Zone + USS Hornet (CV-12) carrier
 * silhouette for Apollo 11 Stage 5: TEI, Reentry & Splashdown
 * (`TEI_REENTRY_SPLASHDOWN`).
 *
 * Coordinate conventions:
 * - CG-centered CM-107 Solo body frame (matching `physics/reentryPhysics.ts`):
 *     +Z = CM forward apex / docking tunnel / parachute riser deck (`z = +2.18..+2.48 m`)
 *     -Z = Blunt AVCOAT spherical-cap aft heat shield (`z = -1.05..-1.48 m`)
 *     +X = Dorsal crew hatch & aerodynamic lift-up vector (`0 deg` bank)
 *     +Y = Starboard/port orthogonal axis (`X x Y = Z`)
 * - CG-centered Jettisoned SM-Only body frame (`zShift = -3.60 m` from CSM frame):
 *     z = -5.98 m : Cold AJ10-137 SPS vacuum nozzle exit
 *     z = -2.10 m : SM aft bulkhead
 *     z = +0.50 m : 4x SM RCS thruster quads
 *     z = +2.55 m : Exposed forward SM/CM separation bulkhead
 * - `EARTH_RECOVERY_ENU` frame:
 *     Origin `[0, 0, 0]` = Pacific Ocean splashdown recovery target at `z = 0` MSL
 *     Earth center = `[0, 0, -EARTH_RADIUS]`
 *     USS Hornet (`CV-12`) = `[420, 140, 0]` (~443 m ENE of splashdown target)
 *
 * Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

import {
  CM_REENTRY_SPEC,
  EARTH_RADIUS,
  type Quat,
  type RcsJetState,
  type Vec3,
} from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import {
  clamp,
  vec3Add,
  vec3Cross,
  vec3Normalize,
  vec3Scale,
  worldToCameraRelative,
  type Vec3Mut,
} from "../math";
import { PALETTE, withAlpha, type Rgba } from "../palette";
import { CSM_GEOMETRY_CONSTANTS, buildSpsBellDynamicGeometry } from "./csmGeometry";
import { evaluateEarthLocalUpEnu } from "./kscPadGeometry";
import { addSolidFrustum, pushWireFrustumZ, sphericalCurvatureDropM } from "./primitives";

/** Authentic Apollo 11 CM-107 Solo, SM-Only, ELS Parachutes & USS Hornet recovery dimensions (m). */
export const CM_REENTRY_GEOMETRY_CONSTANTS = {
  /** Axial shift converting CSM-local Z stations to CG-centered CM-107 Solo Z stations (m). */
  cmSoloZOffsetM: -7.2,
  /** CM-107 blunt heat-shield base radius (m; authentic 3.91 m diameter). */
  cmBaseRadiusM: CSM_GEOMETRY_CONSTANTS.cmBaseRadiusM,
  /** CM-107 forward pressure-hull apex radius (m). */
  cmTopRadiusM: CSM_GEOMETRY_CONSTANTS.cmTopRadiusM,
  /** CM-107 aft heat-shield rim Z in CG-centered CM body frame (m). */
  cmHeatShieldRimZM: CSM_GEOMETRY_CONSTANTS.smTopZM - 7.2, // -1.05 m
  /** CM-107 blunt AVCOAT spherical-cap stagnation apex Z in CG-centered CM body frame (m). */
  cmHeatShieldApexZM: -1.48,
  /** CM-107 forward pressure-hull top Z in CG-centered CM body frame (m; 3.23 m cone height). */
  cmTopZM: CSM_GEOMETRY_CONSTANTS.cmTopZM - 7.2, // +2.18 m
  /** CM-107 forward parachute/docking collar top Z in CG-centered CM body frame (m). */
  cmApexCollarZM: CSM_GEOMETRY_CONSTANTS.cmDockingCollarZM - 7.2, // +2.48 m
  /** CM-107 ELS parachute riser attach deck Z in CG-centered CM body frame (m). */
  cmChuteDeckZM: 2.34,
  /** Commander / crew window eye position in CG-centered CM-107 Solo body frame (m). */
  cmSoloWindowEyeBodyM: [0.68, 0.34, 1.18] as Vec3,
  /** Default pitch elevation of CM-107 Solo window sightline in body frame (rad). */
  cmSoloWindowPitchRad: 0.42,
  /** Default yaw offset of CM-107 Solo window sightline in body frame (rad). */
  cmSoloWindowYawRad: 0.14,
  /** Default unit look axis of CM-107 Solo window in body frame (shared by camera & reticle). */
  cmSoloWindowLookAxisBody: [
    Math.cos(0.42) * Math.cos(0.14),
    Math.cos(0.42) * Math.sin(0.14),
    Math.sin(0.42),
  ] as Vec3,
  /** Axial shift converting CSM-local Z stations to CG-centered jettisoned SM-Only Z stations (m). */
  smOnlyZOffsetM: -3.6,
  /** SM-Only aft bulkhead Z in CG-centered SM body frame (m). */
  smOnlyBaseZM: CSM_GEOMETRY_CONSTANTS.smBaseZM - 3.6, // -2.10 m
  /** SM-Only exposed forward separation bulkhead Z in CG-centered SM body frame (m). */
  smOnlyTopZM: CSM_GEOMETRY_CONSTANTS.smTopZM - 3.6, // +2.55 m
  /** Conical ribbon drogue parachute canopy radius (m; 5.0 m diameter). */
  drogueRadiusM: 2.5,
  /** Ringsail main parachute canopy radius (m; authentic 25.4 m diameter). */
  mainChuteRadiusM: 12.7,
  /** Pacific Ocean solid Earth sphere-cap depth occluder radius (m; inset 36 m below MSL). */
  pacificOccluderRadiusM: EARTH_RADIUS - 36.0,
  /** USS Hornet (CV-12) recovery aircraft carrier position in `EARTH_RECOVERY_ENU` (m). */
  hornetPositionEnuM: [420, 140, 0] as Vec3,
  /** USS Hornet (CV-12) heading angle clockwise from North (rad; ~015 deg NNE into trade winds). */
  hornetHeadingRad: 0.26,
  /** USS Hornet (CV-12) flight deck elevation above sea level (m). */
  hornetDeckHeightM: 16.5,
} as const;

/** Static GPU-ready Pacific Ocean recovery environment + USS Hornet (CV-12) geometry. */
export interface PacificRecoveryGeometry {
  readonly originEnuM: Vec3;
  readonly wireframe: LineSegmentBatch;
  readonly occluder: SolidMeshData;
}

type RgbaMut = [number, number, number, number];

// ============================================================================
// MODULE-LEVEL ZERO-ALLOCATION SCRATCH BUFFERS FOR PER-FRAME PLASMA & CHUTES
// ============================================================================

const _v0: Vec3Mut = [0, 0, 0];
const _v1: Vec3Mut = [0, 0, 0];
const _v2: Vec3Mut = [0, 0, 0];
const _v3: Vec3Mut = [0, 0, 0];
const _flowDir: Vec3Mut = [0, 0, -1];
const _basisU: Vec3Mut = [1, 0, 0];
const _basisV: Vec3Mut = [0, 1, 0];
const _shieldDir: Vec3Mut = [0, 0, -1];
const _shieldU: Vec3Mut = [1, 0, 0];
const _shieldV: Vec3Mut = [0, 1, 0];
const _stagPt: Vec3Mut = [0, 0, 0];
const _ringCenter: Vec3Mut = [0, 0, 0];
const _prevRingPts: Vec3Mut[] = Array.from({ length: 16 }, () => [0, 0, 0]);
const _curRingPts: Vec3Mut[] = Array.from({ length: 16 }, () => [0, 0, 0]);
const _chuteApex: Vec3Mut = [0, 0, 0];
const _chuteAxis: Vec3Mut = [0, 0, 1];
const _chuteU: Vec3Mut = [1, 0, 0];
const _chuteV: Vec3Mut = [0, 1, 0];
const _canopyAxis: Vec3Mut = [0, 0, 1];
const _canopyU: Vec3Mut = [1, 0, 0];
const _canopyV: Vec3Mut = [0, 1, 0];
const _confluence: Vec3Mut = [0, 0, 0];
const _skirtCenter: Vec3Mut = [0, 0, 0];
const _colScratch: RgbaMut = [1, 1, 1, 1];
const _colScratch2: RgbaMut = [1, 1, 1, 1];
const _rcsRoot: Vec3Mut = [0, 0, 0];
const _rcsDir: Vec3Mut = [0, 0, 1];
const _rcsTip: Vec3Mut = [0, 0, 0];
const _rcsMid: Vec3Mut = [0, 0, 0];
const _rcsU: Vec3Mut = [1, 0, 0];
const _rcsV: Vec3Mut = [0, 1, 0];
const _exitRel: Vec3Mut = [0, 0, 0];

/** Static Ringsail canopy dome elevation fractions (hoisted for zero per-frame allocations). */
const RINGSAIL_Z_FRACS: readonly number[] = [0.0, 0.36, 0.74, 1.0];
/** Static Ringsail canopy dome radius fractions (hoisted for zero per-frame allocations). */
const RINGSAIL_R_FRACS: readonly number[] = [1.0, 0.94, 0.66, 0.2];
/** Static AJ10-137 SPS vacuum plume axial ring fractions (hoisted for zero per-frame allocations). */
const SPS_RING_FRACS: readonly number[] = [0.06, 0.22, 0.44, 0.7, 1.0];

/** Rotate `(vx, vy, vz)` by unit quaternion `q` into `out` (zero allocations). */
function rotateQuatXYZInto(q: Quat, vx: number, vy: number, vz: number, out: Vec3Mut): void {
  const len = Math.hypot(q[0], q[1], q[2], q[3]);
  const inv = len > 1e-12 ? 1 / len : 0;
  const w = inv > 0 ? q[0] * inv : 1;
  const qx = q[1] * inv;
  const qy = q[2] * inv;
  const qz = q[3] * inv;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[0] = vx + w * tx + (qy * tz - qz * ty);
  out[1] = vy + w * ty + (qz * tx - qx * tz);
  out[2] = vz + w * tz + (qx * ty - qy * tx);
}

/** Normalize `(x, y, z)` into `out` with fallback `(fx, fy, fz)` (zero allocations). */
function normalizeXYZInto(
  x: number,
  y: number,
  z: number,
  fx: number,
  fy: number,
  fz: number,
  out: Vec3Mut
): void {
  const len = Math.hypot(x, y, z);
  if (!Number.isFinite(len) || len <= 1e-12) {
    out[0] = fx;
    out[1] = fy;
    out[2] = fz;
    return;
  }
  const inv = 1 / len;
  out[0] = x * inv;
  out[1] = y * inv;
  out[2] = z * inv;
}

/** Build an orthonormal basis `(outU, outV)` perpendicular to unit vector `n` (zero allocations). */
function buildOrthonormalBasisInto(n: Vec3, outU: Vec3Mut, outV: Vec3Mut): void {
  const rx = Math.abs(n[2]) < 0.85 ? 0 : 1;
  const ry = 0;
  const rz = Math.abs(n[2]) < 0.85 ? 1 : 0;
  const ux = n[1] * rz - n[2] * ry;
  const uy = n[2] * rx - n[0] * rz;
  const uz = n[0] * ry - n[1] * rx;
  normalizeXYZInto(ux, uy, uz, 1, 0, 0, outU);
  outV[0] = n[1] * outU[2] - n[2] * outU[1];
  outV[1] = n[2] * outU[0] - n[0] * outU[2];
  outV[2] = n[0] * outU[1] - n[1] * outU[0];
}

/** Linearly interpolate two RGBA colors into `out` with explicit alpha multiplier (zero allocations). */
function lerpRgbaInto(a: Rgba, b: Rgba, t: number, alphaScale: number, out: RgbaMut): void {
  const s = clamp(t, 0, 1);
  const inv = 1 - s;
  out[0] = a[0] * inv + b[0] * s;
  out[1] = a[1] * inv + b[1] * s;
  out[2] = a[2] * inv + b[2] * s;
  out[3] = clamp((a[3] * inv + b[3] * s) * alphaScale, 0, 1);
}

/** Push a circle into `batch` using zero heap allocations. */
function pushCircleZeroAlloc(
  batch: LineSegmentBatch,
  center: Vec3,
  u: Vec3,
  v: Vec3,
  radius: number,
  segments: number,
  color: Rgba,
  widthPx: number,
  glowWeight: number,
  phaseOffsetRad = 0
): void {
  const step = (Math.PI * 2) / segments;
  for (let i = 0; i < segments; i++) {
    const a0 = i * step + phaseOffsetRad;
    const a1 = (i + 1) * step + phaseOffsetRad;
    const c0 = Math.cos(a0) * radius;
    const s0 = Math.sin(a0) * radius;
    const c1 = Math.cos(a1) * radius;
    const s1 = Math.sin(a1) * radius;
    _v0[0] = center[0] + u[0] * c0 + v[0] * s0;
    _v0[1] = center[1] + u[1] * c0 + v[1] * s0;
    _v0[2] = center[2] + u[2] * c0 + v[2] * s0;
    _v1[0] = center[0] + u[0] * c1 + v[0] * s1;
    _v1[1] = center[1] + u[1] * c1 + v[1] * s1;
    _v1[2] = center[2] + u[2] * c1 + v[2] * s1;
    batch.pushSegment(_v0, _v1, color, widthPx, glowWeight);
  }
}

/** Compute a point on the CG-centered CM-107 Solo conical outer skin at axial fraction `t in [0, 1]`. */
function cmSoloSkinPoint(t: number, angleRad: number, radialInset = 0): Vec3 {
  const c = CM_REENTRY_GEOMETRY_CONSTANTS;
  const r = c.cmBaseRadiusM + (c.cmTopRadiusM - c.cmBaseRadiusM) * t + radialInset;
  const z = c.cmHeatShieldRimZM + (c.cmTopZM - c.cmHeatShieldRimZM) * t;
  return [Math.cos(angleRad) * r, Math.sin(angleRad) * r, z];
}

// ============================================================================
// 1. CM-107 COMMAND MODULE SOLO GEOMETRY (CG-CENTERED BLUNT 32.5° CONE)
// ============================================================================

/**
 * Build the authentic Apollo Block II **CM-107 Command Module Solo** Chimera
 * wireframe (and optional watertight Pass 1 matte-void depth occluder):
 * - CG-centered 32.5° blunt conical pressure hull (`r_base = 1.955 m`, `h = 3.23 m`)
 * - Spherical-cap **AVCOAT aft heat shield** whose color & HDR bloom glow scale
 *   smoothly with `heatIntensity in [0, 1]` (cold bronze -> orange -> white-gold!)
 * - Unified crew hatch, forward triangular rendezvous windows & side windows
 * - Forward apex ELS parachute/docking deck & 3 riser attachment cleats
 * - 12-jet CM-RCS aft thruster port markings
 */
export function buildCmSoloGeometry(
  batch: LineSegmentBatch,
  occluder: SolidMeshBuilder | null = null,
  heatIntensity = 0
): void {
  const c = CM_REENTRY_GEOMETRY_CONSTANTS;
  const heat = clamp(Number.isFinite(heatIntensity) ? heatIntensity : 0, 0, 1);

  // Heat-shield semantic color & bloom ramp: cold bronze -> orange -> incandescent white-gold
  const shieldColor: Rgba =
    heat < 0.5
      ? [
          PALETTE.cmHeatShieldCold[0] * (1 - heat * 2) + PALETTE.cmHeatShieldWarm[0] * (heat * 2),
          PALETTE.cmHeatShieldCold[1] * (1 - heat * 2) + PALETTE.cmHeatShieldWarm[1] * (heat * 2),
          PALETTE.cmHeatShieldCold[2] * (1 - heat * 2) + PALETTE.cmHeatShieldWarm[2] * (heat * 2),
          0.95,
        ]
      : [
          PALETTE.cmHeatShieldWarm[0] * (1 - (heat - 0.5) * 2) +
            PALETTE.cmHeatShieldHot[0] * ((heat - 0.5) * 2),
          PALETTE.cmHeatShieldWarm[1] * (1 - (heat - 0.5) * 2) +
            PALETTE.cmHeatShieldHot[1] * ((heat - 0.5) * 2),
          PALETTE.cmHeatShieldWarm[2] * (1 - (heat - 0.5) * 2) +
            PALETTE.cmHeatShieldHot[2] * ((heat - 0.5) * 2),
          1.0,
        ];
  const shieldGlow = 0.16 + 0.84 * heat;

  // 1. Conical CM-107 Pressure Hull (`z = -1.05 m .. +2.18 m`, 3.23 m tall)
  pushWireFrustumZ(batch, {
    zBottom: c.cmHeatShieldRimZM,
    zTop: c.cmTopZM,
    rBottom: c.cmBaseRadiusM,
    rTop: c.cmTopRadiusM,
    ringSegments: 28,
    ribCount: 12,
    hoopFracs: [0, 0.22, 0.48, 0.74, 1.0],
    ringColor: PALETTE.csmHullPrimary,
    ribColor: PALETTE.csmHullSecondary,
    ringWidthPx: 1.65,
    ribWidthPx: 1.2,
  });

  // 2. Aft Spherical-Cap AVCOAT Heat Shield (`z = -1.05 m -> -1.48 m` stagnation dome)
  const capDepth = c.cmHeatShieldRimZM - c.cmHeatShieldApexZM; // 0.43 m convex dome
  const capFracs = [0.0, 0.28, 0.58, 0.84];
  const capRadii = capFracs.map((f) => c.cmBaseRadiusM * Math.cos(f * Math.PI * 0.48));
  const capZs = capFracs.map((f) => c.cmHeatShieldRimZM - capDepth * Math.sin(f * Math.PI * 0.48));

  // Toroidal aft heatshield lip rings
  batch.pushCircle(
    [0, 0, c.cmHeatShieldRimZM + 0.04],
    [1, 0, 0],
    [0, 1, 0],
    c.cmBaseRadiusM + 0.035,
    28,
    shieldColor,
    1.85,
    shieldGlow
  );

  for (let i = 0; i < capFracs.length; i++) {
    const isStag = i >= 2;
    batch.pushCircle(
      [0, 0, capZs[i]],
      [1, 0, 0],
      [0, 1, 0],
      capRadii[i],
      isStag ? 18 : 28,
      shieldColor,
      isStag ? 1.55 : 1.4,
      shieldGlow * (0.78 + 0.22 * (i / 3))
    );
  }

  // 12 radial AVCOAT heat-shield meridian ribs converging at stagnation center
  const apexPt: Vec3 = [0, 0, c.cmHeatShieldApexZM];
  for (let k = 0; k < 12; k++) {
    const a = (k / 12) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    let prev: Vec3 = [ca * capRadii[0], sa * capRadii[0], capZs[0]];
    for (let i = 1; i < capFracs.length; i++) {
      const cur: Vec3 = [ca * capRadii[i], sa * capRadii[i], capZs[i]];
      batch.pushSegment(prev, cur, shieldColor, 1.15, shieldGlow * 0.85);
      prev = cur;
    }
    batch.pushSegment(prev, apexPt, shieldColor, 1.2, shieldGlow);
  }

  // 3. Forward Triangular Rendezvous Windows (+X dorsal slope, +/-22 deg)
  for (const sign of [1, -1] as const) {
    const aCenter = sign * 0.38;
    const da = 0.16;
    const winPts: Vec3[] = [
      cmSoloSkinPoint(0.54, aCenter - da, 0.02),
      cmSoloSkinPoint(0.54, aCenter + da, 0.02),
      cmSoloSkinPoint(0.78, aCenter + da * 0.55, 0.02),
      cmSoloSkinPoint(0.78, aCenter - da * 0.55, 0.02),
    ];
    batch.pushPolyline(winPts, PALETTE.csmDockingCyan, 1.55, 0.45, true);
  }

  // 4. Crew Side Observation Windows (+/-88 deg)
  for (const sign of [1, -1] as const) {
    const aCenter = sign * 1.54;
    const da = 0.14;
    const sideWin: Vec3[] = [
      cmSoloSkinPoint(0.34, aCenter - da, 0.02),
      cmSoloSkinPoint(0.34, aCenter + da, 0.02),
      cmSoloSkinPoint(0.56, aCenter + da, 0.02),
      cmSoloSkinPoint(0.56, aCenter - da, 0.02),
    ];
    batch.pushPolyline(sideWin, PALETTE.lmWindowFrame, 1.35, 0.2, true);
  }

  // 5. Unified Crew Hatch on +X Dorsal Face (`t in [0.18, 0.46]`)
  const hatchPts: Vec3[] = [
    cmSoloSkinPoint(0.18, -0.24, 0.02),
    cmSoloSkinPoint(0.18, 0.24, 0.02),
    cmSoloSkinPoint(0.46, 0.24, 0.02),
    cmSoloSkinPoint(0.46, -0.24, 0.02),
  ];
  batch.pushPolyline(hatchPts, PALETTE.csmHullPrimary, 1.4, 0, true);

  // 6. 12-Jet CM-RCS Aft Thruster Port Marks (two redundant 6-jet rings near z = -0.45 m)
  const cmRcsAngles = [0, 0.52, 1.05, 1.57, 2.09, 2.62, 3.14, 3.67, 4.19, 4.71, 5.24, 5.76];
  for (let i = 0; i < cmRcsAngles.length; i++) {
    const a = cmRcsAngles[i];
    const tPort = i % 2 === 0 ? 0.18 : 0.14;
    const center = cmSoloSkinPoint(tPort, a, 0.025);
    const n = vec3Normalize([Math.cos(a), Math.sin(a), 0.45]);
    const u = vec3Normalize(vec3Cross(n, [0, 0, 1]));
    const v = vec3Cross(n, u);
    batch.pushCircle(center, u, v, 0.075, 6, PALETTE.csmHeatshieldAmber, 1.15, 0.25);
  }

  // 7. Forward Apex Parachute Deck & Docking Collar (`z = +2.18..+2.48 m`)
  pushWireFrustumZ(batch, {
    zBottom: c.cmTopZM,
    zTop: c.cmApexCollarZM,
    rBottom: 0.5,
    rTop: 0.46,
    ringSegments: 18,
    ribCount: 6,
    hoopFracs: [0, 0.5, 1.0],
    ringColor: PALETTE.csmHullPrimary,
    ribColor: PALETTE.csmDockingCyan,
    ringWidthPx: 1.5,
    ribWidthPx: 1.1,
    glowWeight: 0.22,
  });

  // 3 ELS main parachute riser attach lugs & drogue mortar wells at 120 deg intervals
  for (let i = 0; i < 3; i++) {
    const a = (i / 3) * Math.PI * 2 + Math.PI / 6;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    batch.pushSegment(
      [ca * 0.44, sa * 0.44, c.cmTopZM + 0.04],
      [ca * 0.28, sa * 0.28, c.cmChuteDeckZM],
      PALETTE.chuteRiser,
      1.25,
      0.22
    );
  }

  // 8. Watertight Solid Depth Occluder (Pass 1 matte-void hidden-line mask)
  if (occluder) {
    const inset = 0.03;
    // Aft spherical-cap AVCOAT heat shield solid stack
    addSolidFrustum(
      occluder,
      c.cmHeatShieldApexZM + 0.02,
      capZs[2],
      0.14,
      Math.max(0.2, capRadii[2] - inset),
      18
    );
    addSolidFrustum(
      occluder,
      capZs[2],
      c.cmHeatShieldRimZM,
      Math.max(0.2, capRadii[2] - inset),
      c.cmBaseRadiusM - inset,
      20
    );
    // Main CM conical pressure hull
    addSolidFrustum(
      occluder,
      c.cmHeatShieldRimZM,
      c.cmTopZM,
      c.cmBaseRadiusM - inset,
      c.cmTopRadiusM - inset,
      20
    );
    // Forward ELS apex collar
    addSolidFrustum(occluder, c.cmTopZM, c.cmApexCollarZM - 0.02, 0.47, 0.43, 14);
  }
}

// ============================================================================
// 2. JETTISONED SERVICE MODULE ONLY GEOMETRY (`sm-jettisoned`)
// ============================================================================

/**
 * Push a curved panel outline on a cylinder of radius `r` spanning `[ang0, ang1]` and `[z0, z1]`.
 */
function pushSmRadiatorPanel(
  batch: LineSegmentBatch,
  r: number,
  ang0: number,
  ang1: number,
  z0: number,
  z1: number,
  arcSteps: number,
  louverRows: number,
  frameColor: Rgba,
  louverColor: Rgba
): void {
  const botPts: Vec3[] = [];
  const topPts: Vec3[] = [];
  for (let i = 0; i <= arcSteps; i++) {
    const a = ang0 + ((ang1 - ang0) * i) / arcSteps;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    botPts.push([ca * r, sa * r, z0]);
    topPts.push([ca * r, sa * r, z1]);
  }
  batch.pushPolyline(botPts, frameColor, 1.1, 0, false);
  batch.pushPolyline(topPts, frameColor, 1.1, 0, false);
  batch.pushSegment(botPts[0], topPts[0], frameColor, 1.1, 0);
  batch.pushSegment(botPts[arcSteps], topPts[arcSteps], frameColor, 1.1, 0);

  for (let row = 1; row < louverRows; row++) {
    const z = z0 + ((z1 - z0) * row) / louverRows;
    const pts: Vec3[] = [];
    for (let i = 0; i <= arcSteps; i++) {
      const a = ang0 + ((ang1 - ang0) * i) / arcSteps;
      pts.push([Math.cos(a) * r, Math.sin(a) * r, z]);
    }
    batch.pushPolyline(pts, louverColor, 0.82, 0.14, false);
  }
}

/**
 * Build the CG-centered jettisoned **Service Module Only** (`sm-jettisoned`)
 * Chimera wireframe + optional watertight solid occluder:
 * - Cylindrical SM hull (`r = 1.955 m`, length `4.65 m`)
 * - 6 bay radiator panel grids (4 EPS + 2 ECS)
 * - 4x SM-RCS thruster quads at 90 deg intervals
 * - Cold AJ10-137 SPS vacuum bell
 * - Exposed forward CM/SM separation bulkhead (radial sector walls, inner core
 *   tunnel, severed umbilical stub, and exposed fuel/cryo tank rings!)
 */
export function buildSmOnlyGeometry(
  batch: LineSegmentBatch,
  occluder: SolidMeshBuilder | null = null
): void {
  const c = CSM_GEOMETRY_CONSTANTS;
  const zOff = CM_REENTRY_GEOMETRY_CONSTANTS.smOnlyZOffsetM;
  const z = (val: number): number => val + zOff;

  // 1. Cylindrical SM outer hull (`z = -2.10..+2.55 m`)
  pushWireFrustumZ(batch, {
    zBottom: z(c.smBaseZM),
    zTop: z(c.smTopZM),
    rBottom: c.smRadiusM,
    rTop: c.smRadiusM,
    ringSegments: 28,
    ribCount: 12,
    hoopFracs: [0, 0.14, 0.38, 0.64, 0.88, 1.0],
    ringColor: PALETTE.csmHullPrimary,
    ribColor: PALETTE.csmHullSecondary,
    ringWidthPx: 1.55,
    ribWidthPx: 1.15,
  });

  // 2. Aft heatshield bulkhead radial struts & SPS mounting collar
  const aftZ = z(c.smBaseZM);
  batch.pushCircle([0, 0, aftZ], [1, 0, 0], [0, 1, 0], 1.32, 20, PALETTE.csmHullSecondary, 1.2, 0);
  batch.pushCircle(
    [0, 0, aftZ],
    [1, 0, 0],
    [0, 1, 0],
    0.65,
    16,
    PALETTE.csmHeatshieldAmber,
    1.15,
    0
  );
  for (let i = 0; i < 8; i++) {
    const a = (i / 8) * Math.PI * 2;
    batch.pushSegment(
      [Math.cos(a) * 0.65, Math.sin(a) * 0.65, aftZ],
      [Math.cos(a) * c.smRadiusM, Math.sin(a) * c.smRadiusM, aftZ],
      PALETTE.csmHullDetail,
      0.95,
      0
    );
  }

  // 3. 6 SM Equipment Bay Radiator Panels
  const radR = c.smRadiusM + 0.012;
  const bayAnglesDeg: readonly [number, number, number, number][] = [
    [14, 72, 1.95, 5.55],
    [108, 166, 1.95, 5.55],
    [194, 252, 1.95, 5.55],
    [288, 346, 1.95, 5.55],
    [76, 104, 1.9, 3.45],
    [256, 284, 1.9, 3.45],
  ];
  for (const [deg0, deg1, bz0, bz1] of bayAnglesDeg) {
    const a0 = (deg0 * Math.PI) / 180;
    const a1 = (deg1 * Math.PI) / 180;
    const isEcs = deg1 - deg0 < 40;
    pushSmRadiatorPanel(
      batch,
      radR,
      a0,
      a1,
      z(bz0),
      z(bz1),
      isEcs ? 3 : 5,
      isEcs ? 4 : 6,
      PALETTE.csmHullSecondary,
      PALETTE.csmRadiatorCyan
    );
  }

  // 4. 4x SM-RCS Thruster Quads at 90 deg intervals
  const quadAngles = [0, Math.PI * 0.5, Math.PI, Math.PI * 1.5];
  const qZ = z(c.smRcsQuadZM);
  for (let q = 0; q < 4; q++) {
    const ang = quadAngles[q];
    const ca = Math.cos(ang);
    const sa = Math.sin(ang);
    const tx = -sa;
    const ty = ca;
    const rInner = c.smRadiusM - 0.02;
    const rOuter = c.smRcsQuadRadiusM + 0.16;
    const hw = 0.24;
    const hh = 0.42;
    const innerRect: Vec3[] = [
      [ca * rInner - tx * hw, sa * rInner - ty * hw, qZ - hh],
      [ca * rInner + tx * hw, sa * rInner + ty * hw, qZ - hh],
      [ca * rInner + tx * hw, sa * rInner + ty * hw, qZ + hh],
      [ca * rInner - tx * hw, sa * rInner - ty * hw, qZ + hh],
    ];
    const outerRect: Vec3[] = [
      [ca * rOuter - tx * (hw * 0.72), sa * rOuter - ty * (hw * 0.72), qZ - hh * 0.65],
      [ca * rOuter + tx * (hw * 0.72), sa * rOuter + ty * (hw * 0.72), qZ - hh * 0.65],
      [ca * rOuter + tx * (hw * 0.72), sa * rOuter + ty * (hw * 0.72), qZ + hh * 0.65],
      [ca * rOuter - tx * (hw * 0.72), sa * rOuter - ty * (hw * 0.72), qZ + hh * 0.65],
    ];
    batch.pushPolyline(innerRect, PALETTE.csmHullSecondary, 1.1, 0, true);
    batch.pushPolyline(outerRect, PALETTE.csmHullPrimary, 1.35, 0, true);
    for (let k = 0; k < 4; k++) {
      batch.pushSegment(innerRect[k], outerRect[k], PALETTE.csmHullSecondary, 1.0, 0);
    }

    const hub: Vec3 = [ca * (c.smRcsQuadRadiusM + 0.1), sa * (c.smRcsQuadRadiusM + 0.1), qZ];
    const nozzleDirs: Vec3[] = [
      [0, 0, 1],
      [0, 0, -1],
      [tx, ty, 0],
      [-tx, -ty, 0],
    ];
    for (const dir of nozzleDirs) {
      const tip: Vec3 = [hub[0] + dir[0] * 0.34, hub[1] + dir[1] * 0.34, hub[2] + dir[2] * 0.34];
      batch.pushSegment(hub, tip, PALETTE.csmHullPrimary, 1.15, 0);
      const ref: Vec3 = Math.abs(dir[2]) < 0.8 ? [0, 0, 1] : [1, 0, 0];
      const u = vec3Normalize(vec3Cross(dir, ref));
      const v = vec3Cross(dir, u);
      batch.pushCircle(tip, u, v, 0.09, 8, PALETTE.csmDockingCyan, 1.0, 0.2);
    }
  }

  // 5. Exposed Forward Separation Bulkhead (`z = +2.55 m`)!
  const fwdZ = z(c.smTopZM);
  // Outer pyrotechnic separation ring & inner helium-tunnel core
  batch.pushCircle(
    [0, 0, fwdZ + 0.02],
    [1, 0, 0],
    [0, 1, 0],
    c.smRadiusM - 0.08,
    24,
    PALETTE.csmHeatshieldAmber,
    1.55,
    0.25
  );
  batch.pushCircle(
    [0, 0, fwdZ + 0.02],
    [1, 0, 0],
    [0, 1, 0],
    0.58,
    16,
    PALETTE.csmHullPrimary,
    1.35,
    0.1
  );
  // 6 radial sector-bay separation bulkheads
  for (let i = 0; i < 6; i++) {
    const a = (i / 6) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    batch.pushSegment(
      [ca * 0.58, sa * 0.58, fwdZ + 0.02],
      [ca * (c.smRadiusM - 0.08), sa * (c.smRadiusM - 0.08), fwdZ + 0.02],
      PALETTE.csmHullSecondary,
      1.2,
      0
    );
    // Exposed internal sector propellant / cryo tank cap ring
    const midA = a + Math.PI / 6;
    batch.pushCircle(
      [Math.cos(midA) * 1.24, Math.sin(midA) * 1.24, fwdZ + 0.02],
      [1, 0, 0],
      [0, 1, 0],
      0.38,
      10,
      PALETTE.csmHullDetail,
      0.95,
      0
    );
  }
  // Severed SM-to-CM umbilical connector stub protruding forward at -30 deg
  const umbAng = -0.52;
  const ux = Math.cos(umbAng) * (c.smRadiusM - 0.1);
  const uy = Math.sin(umbAng) * (c.smRadiusM - 0.1);
  batch.pushSegment(
    [ux, uy, fwdZ - 0.25],
    [ux, uy, fwdZ + 0.34],
    PALETTE.csmHeatshieldAmber,
    1.5,
    0.3
  );

  // 6. Cold AJ10-137 SPS Vacuum Engine Bell
  buildSpsBellDynamicGeometry(batch, 0, 0, false, zOff);

  // 7. Watertight Solid Depth Occluder
  if (occluder) {
    const inset = 0.03;
    addSolidFrustum(
      occluder,
      z(c.smBaseZM + inset),
      z(c.smTopZM - inset),
      c.smRadiusM - inset,
      c.smRadiusM - inset,
      20
    );
  }
}

// ============================================================================
// 3. ZERO-ALLOCATION HYPERSONIC PLASMA BOW SHOCK & TRAILING IONIZED WAKE
// ============================================================================

/**
 * Push a luminous multi-shell wireframe **hypersonic plasma bow shock cone &
 * turbulent trailing ionized wake** wrapping CM-107's blunt AVCOAT heat shield
 * into `batch` (typically additive HDR bloom `plumeBatch`).
 *
 * ZERO per-frame heap allocations!
 *
 * @param batch Destination `LineSegmentBatch` (camera-relative coordinates).
 * @param cmPos Camera-relative CM-107 structural center (m).
 * @param cmAtt CM-107 attitude quaternion (`body -> ENU`).
 * @param velDir Unit (or unnormalized) velocity direction in world/camera-relative frame.
 * @param plasmaIntensity Normalized `[0, 1]` ionized plasma sheath glow intensity.
 * @param heatShieldTempK AVCOAT heat-shield surface temperature (K; `300 -> 2,750 K`).
 * @param nowMs High-resolution animation timestamp (ms).
 */
export function pushEntryPlasmaBowShock(
  batch: LineSegmentBatch,
  cmPos: Vec3,
  cmAtt: Quat,
  velDir: Vec3,
  plasmaIntensity: number,
  heatShieldTempK: number,
  nowMs: number
): void {
  if (!Number.isFinite(plasmaIntensity) || plasmaIntensity <= 0.01) {
    return;
  }
  const intensity = clamp(plasmaIntensity, 0, 1);
  const tempK = Number.isFinite(heatShieldTempK) ? heatShieldTempK : 1200;
  const tempT = clamp((tempK - 550) / 2_150, 0, 1);
  const timeSec = (Number.isFinite(nowMs) ? nowMs : 0) * 0.001;

  // Determine unit airflow direction (`+flowDir` = direction CM is plunging into air)
  rotateQuatXYZInto(cmAtt, 0, 0, -1, _shieldDir);
  normalizeXYZInto(
    velDir[0],
    velDir[1],
    velDir[2],
    _shieldDir[0],
    _shieldDir[1],
    _shieldDir[2],
    _flowDir
  );
  buildOrthonormalBasisInto(_flowDir, _basisU, _basisV);

  // Stagnation bow-shock nose sits ~2.25 m ahead of CM center along +flowDir so the
  // detached parabolic shock completely envelopes the blunt heat shield across 0..25 deg AoA!
  const pulse = 1 + 0.035 * Math.sin(timeSec * 34) + 0.02 * Math.cos(timeSec * 57);
  const standOffM = 2.25 * pulse;
  _stagPt[0] = cmPos[0] + _flowDir[0] * standOffM;
  _stagPt[1] = cmPos[1] + _flowDir[1] * standOffM;
  _stagPt[2] = cmPos[2] + _flowDir[2] * standOffM;

  // Color progression with heatShieldTempK:
  //   low -> warm amber, mid -> blazing orange-crimson, peak (2700 K) -> incandescent white-gold!
  if (tempT < 0.5) {
    lerpRgbaInto(
      PALETTE.plasmaBowAmber,
      PALETTE.plasmaBowCrimson,
      tempT * 2,
      0.55 + 0.45 * intensity,
      _colScratch
    );
  } else {
    lerpRgbaInto(
      PALETTE.plasmaBowCrimson,
      PALETTE.plasmaBowWhite,
      (tempT - 0.5) * 2,
      0.7 + 0.3 * intensity,
      _colScratch
    );
  }

  // 1. Heated AVCOAT Heat-Shield Face Glow Rings (strictly outside CM's -Z_body spherical cap)
  buildOrthonormalBasisInto(_shieldDir, _shieldU, _shieldV);
  for (let rIdx = 0; rIdx < 2; rIdx++) {
    const faceDist = rIdx === 0 ? 1.56 : 1.16;
    const faceR = rIdx === 0 ? 1.12 : 2.08;
    _ringCenter[0] = cmPos[0] + _shieldDir[0] * faceDist;
    _ringCenter[1] = cmPos[1] + _shieldDir[1] * faceDist;
    _ringCenter[2] = cmPos[2] + _shieldDir[2] * faceDist;
    pushCircleZeroAlloc(
      batch,
      _ringCenter,
      _shieldU,
      _shieldV,
      faceR,
      20,
      _colScratch,
      rIdx === 0 ? 2.1 : 1.85,
      clamp(0.75 + 0.25 * intensity, 0, 1)
    );
  }

  // 2. Inner Parabolic Detached Bow-Shock Shell wrapping blunt heat shield
  //    Stations measure distance swept BACKWARD along -flowDir from `_stagPt`
  const innerRibs = 10;
  const innerStations = 5;
  for (let s = 0; s < innerStations; s++) {
    const f = s / (innerStations - 1); // 0..1
    const backM = 0.12 + f * f * 5.2;
    const radM = (0.95 + 2.75 * Math.pow(f, 0.52)) * (0.96 + 0.05 * Math.sin(timeSec * 29 + s));

    _ringCenter[0] = _stagPt[0] - _flowDir[0] * backM;
    _ringCenter[1] = _stagPt[1] - _flowDir[1] * backM;
    _ringCenter[2] = _stagPt[2] - _flowDir[2] * backM;

    // Stagnation cap glows white-gold at high temp, shifting to crimson-amber further aft
    if (s <= 1) {
      lerpRgbaInto(
        PALETTE.plasmaBowAmber,
        PALETTE.plasmaBowWhite,
        clamp(tempT * 1.15, 0, 1),
        clamp((0.62 + 0.38 * intensity) * (1 - f * 0.25), 0.15, 1),
        _colScratch2
      );
    } else {
      lerpRgbaInto(
        PALETTE.plasmaBowCrimson,
        PALETTE.plasmaBowAmber,
        f,
        clamp((0.52 + 0.48 * intensity) * (1 - f * 0.42), 0.12, 0.96),
        _colScratch2
      );
    }

    const ringGlow = clamp((0.68 + 0.32 * intensity) * (1 - f * 0.3), 0.25, 1.0);
    pushCircleZeroAlloc(
      batch,
      _ringCenter,
      _basisU,
      _basisV,
      radM,
      18,
      _colScratch2,
      2.2 - f * 0.7,
      ringGlow,
      timeSec * 0.35
    );

    // Populate meridional rib vertices & connect to previous shell station
    for (let k = 0; k < innerRibs; k++) {
      const ang = (k / innerRibs) * Math.PI * 2 + timeSec * 0.35;
      const ca = Math.cos(ang) * radM;
      const sa = Math.sin(ang) * radM;
      const cur = _curRingPts[k];
      cur[0] = _ringCenter[0] + _basisU[0] * ca + _basisV[0] * sa;
      cur[1] = _ringCenter[1] + _basisU[1] * ca + _basisV[1] * sa;
      cur[2] = _ringCenter[2] + _basisU[2] * ca + _basisV[2] * sa;

      if (s === 0) {
        batch.pushSegment(_stagPt, cur, _colScratch2, 1.85, 1.0);
      } else {
        batch.pushSegment(_prevRingPts[k], cur, _colScratch2, 1.55 - f * 0.45, ringGlow * 0.9);
      }
    }
    for (let k = 0; k < innerRibs; k++) {
      _prevRingPts[k][0] = _curRingPts[k][0];
      _prevRingPts[k][1] = _curRingPts[k][1];
      _prevRingPts[k][2] = _curRingPts[k][2];
    }
  }

  // 3. Outer Detached Hypersonic Shock Cone (wider luminous crimson/amber envelope)
  const outerStations = 4;
  for (let s = 0; s < outerStations; s++) {
    const f = s / (outerStations - 1);
    const backM = 1.4 + f * 8.2;
    const radM = 2.45 + f * 2.55;
    _ringCenter[0] = _stagPt[0] - _flowDir[0] * backM;
    _ringCenter[1] = _stagPt[1] - _flowDir[1] * backM;
    _ringCenter[2] = _stagPt[2] - _flowDir[2] * backM;

    lerpRgbaInto(
      PALETTE.plasmaBowCrimson,
      PALETTE.plasmaWakeViolet,
      f * 0.72,
      clamp((0.28 + 0.48 * intensity) * (1 - f * 0.65), 0.08, 0.85),
      _colScratch2
    );
    pushCircleZeroAlloc(
      batch,
      _ringCenter,
      _basisU,
      _basisV,
      radM,
      16,
      _colScratch2,
      1.35 - f * 0.4,
      clamp(0.58 * intensity * (1 - f * 0.45), 0.15, 0.88),
      -timeSec * 0.25
    );
  }

  // 4. Turbulent Trailing Ionized Plasma Wake Filaments streaming aft along `-flowDir`
  const wakeStreaks = 12;
  const wakeBaseLenM = 8.0 + 16.5 * intensity;
  for (let k = 0; k < wakeStreaks; k++) {
    const baseAng = (k / wakeStreaks) * Math.PI * 2;
    const phase = timeSec * 7.5 + k * 1.73;
    const streakLen = wakeBaseLenM * (0.72 + 0.34 * Math.sin(phase * 0.45 + k));

    // Root near outer bow-shock rim strictly outside the 22 deg tilted heat-shield rim
    const startBack = 2.8 + (k % 3) * 0.55;
    const startR = 2.65 + (k % 2) * 0.45;
    const ca0 = Math.cos(baseAng) * startR;
    const sa0 = Math.sin(baseAng) * startR;
    _v0[0] = _stagPt[0] - _flowDir[0] * startBack + _basisU[0] * ca0 + _basisV[0] * sa0;
    _v0[1] = _stagPt[1] - _flowDir[1] * startBack + _basisU[1] * ca0 + _basisV[1] * sa0;
    _v0[2] = _stagPt[2] - _flowDir[2] * startBack + _basisU[2] * ca0 + _basisV[2] * sa0;

    // 3 turbulent wake segments fading from crimson-orange -> ionized violet-magenta
    for (let seg = 1; seg <= 3; seg++) {
      const sf = seg / 3;
      const distBack = startBack + sf * streakLen;
      const swayAng = baseAng + 0.24 * Math.sin(phase + seg * 1.3);
      const rWake = startR * (1 - 0.35 * sf) + 0.65 * sf * (1 + 0.4 * Math.cos(phase + seg));
      const ca = Math.cos(swayAng) * rWake;
      const sa = Math.sin(swayAng) * rWake;
      _v1[0] = _stagPt[0] - _flowDir[0] * distBack + _basisU[0] * ca + _basisV[0] * sa;
      _v1[1] = _stagPt[1] - _flowDir[1] * distBack + _basisU[1] * ca + _basisV[1] * sa;
      _v1[2] = _stagPt[2] - _flowDir[2] * distBack + _basisU[2] * ca + _basisV[2] * sa;

      lerpRgbaInto(
        PALETTE.plasmaBowCrimson,
        PALETTE.plasmaWakeViolet,
        clamp(sf * 0.95, 0, 1),
        clamp((0.42 + 0.5 * intensity) * (1 - sf * 0.68), 0.08, 0.9),
        _colScratch2
      );
      batch.pushSegment(
        _v0,
        _v1,
        _colScratch2,
        1.5 - sf * 0.55,
        clamp((0.75 - sf * 0.42) * intensity, 0.12, 0.85)
      );
      _v0[0] = _v1[0];
      _v0[1] = _v1[1];
      _v0[2] = _v1[2];
    }
  }
}

// ============================================================================
// 4. ZERO-ALLOCATION EARTH LANDING SYSTEM (ELS) DROGUE & RINGSAIL PARACHUTES
// ============================================================================

/**
 * Push a single conical ribbon drogue parachute into `batch` (zero allocations).
 */
function pushSingleDrogueChute(
  batch: LineSegmentBatch,
  attachPt: Vec3,
  splayAxis: Vec3,
  riserLenM: number,
  canopyRadiusM: number,
  canopyHeightM: number,
  alphaScale: number
): void {
  buildOrthonormalBasisInto(splayAxis, _canopyU, _canopyV);

  // Riser confluence point
  const confDist = riserLenM * 0.58;
  _confluence[0] = attachPt[0] + splayAxis[0] * confDist;
  _confluence[1] = attachPt[1] + splayAxis[1] * confDist;
  _confluence[2] = attachPt[2] + splayAxis[2] * confDist;

  // Canopy skirt center
  _skirtCenter[0] = attachPt[0] + splayAxis[0] * riserLenM;
  _skirtCenter[1] = attachPt[1] + splayAxis[1] * riserLenM;
  _skirtCenter[2] = attachPt[2] + splayAxis[2] * riserLenM;

  lerpRgbaInto(PALETTE.chuteRiser, PALETTE.chuteRiser, 0, alphaScale, _colScratch);
  batch.pushSegment(attachPt, _confluence, _colScratch, 1.35, 0.12);

  lerpRgbaInto(PALETTE.chuteDrogue, PALETTE.chuteDrogue, 0, alphaScale, _colScratch2);

  // 8 shroud lines from confluence to skirt + conical ribbon bands
  const shrouds = 8;
  const crownDist = riserLenM + canopyHeightM;
  const crownR = canopyRadiusM * 0.28;
  for (let i = 0; i < shrouds; i++) {
    const a = (i / shrouds) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    // Skirt vertex
    _v0[0] = _skirtCenter[0] + (_canopyU[0] * ca + _canopyV[0] * sa) * canopyRadiusM;
    _v0[1] = _skirtCenter[1] + (_canopyU[1] * ca + _canopyV[1] * sa) * canopyRadiusM;
    _v0[2] = _skirtCenter[2] + (_canopyU[2] * ca + _canopyV[2] * sa) * canopyRadiusM;
    batch.pushSegment(_confluence, _v0, _colScratch, 1.0, 0.08);

    // Crown vent vertex
    _v1[0] =
      attachPt[0] + splayAxis[0] * crownDist + (_canopyU[0] * ca + _canopyV[0] * sa) * crownR;
    _v1[1] =
      attachPt[1] + splayAxis[1] * crownDist + (_canopyU[1] * ca + _canopyV[1] * sa) * crownR;
    _v1[2] =
      attachPt[2] + splayAxis[2] * crownDist + (_canopyU[2] * ca + _canopyV[2] * sa) * crownR;
    batch.pushSegment(_v0, _v1, _colScratch2, 1.25, 0.3);
  }

  // 3 conical ribbon concentric hoops + apex vent ring
  for (let r = 0; r < 4; r++) {
    const f = r / 3;
    const d = riserLenM + canopyHeightM * f;
    const rad = canopyRadiusM * (1 - 0.72 * f);
    _ringCenter[0] = attachPt[0] + splayAxis[0] * d;
    _ringCenter[1] = attachPt[1] + splayAxis[1] * d;
    _ringCenter[2] = attachPt[2] + splayAxis[2] * d;
    pushCircleZeroAlloc(
      batch,
      _ringCenter,
      _canopyU,
      _canopyV,
      rad,
      14,
      _colScratch2,
      r === 0 ? 1.6 : 1.2,
      0.34
    );
  }
}

/**
 * Push a single 25.4 m Apollo Ringsail main parachute into `batch` (zero allocations).
 */
function pushSingleRingsailChute(
  batch: LineSegmentBatch,
  attachPt: Vec3,
  splayAxis: Vec3,
  riserLenM: number,
  canopyRadiusM: number,
  domeHeightM: number
): void {
  buildOrthonormalBasisInto(splayAxis, _canopyU, _canopyV);

  // Main suspension riser (CM apex -> confluence)
  const confDist = riserLenM * 0.44;
  _confluence[0] = attachPt[0] + splayAxis[0] * confDist;
  _confluence[1] = attachPt[1] + splayAxis[1] * confDist;
  _confluence[2] = attachPt[2] + splayAxis[2] * confDist;

  batch.pushSegment(attachPt, _confluence, PALETTE.chuteRiser, 1.5, 0.16);

  // Concentric Ringsail rings (alternating white & orange-accented rings, zero allocations)
  for (let s = 0; s < 4; s++) {
    const dist = riserLenM + domeHeightM * RINGSAIL_Z_FRACS[s];
    const rad = canopyRadiusM * RINGSAIL_R_FRACS[s];
    _ringCenter[0] = attachPt[0] + splayAxis[0] * dist;
    _ringCenter[1] = attachPt[1] + splayAxis[1] * dist;
    _ringCenter[2] = attachPt[2] + splayAxis[2] * dist;
    const col = s === 0 || s === 2 ? PALETTE.chuteMainOrange : PALETTE.chuteMainWhite;
    pushCircleZeroAlloc(
      batch,
      _ringCenter,
      _canopyU,
      _canopyV,
      rad,
      20,
      col,
      s === 0 ? 1.8 : 1.35,
      s === 0 ? 0.38 : 0.24
    );
  }

  // 12 shroud suspension lines + alternating Apollo International Orange / White gore ribs
  const gores = 12;
  const zFracs0 = RINGSAIL_Z_FRACS[0];
  const zFracs1 = RINGSAIL_Z_FRACS[1];
  const zFracs2 = RINGSAIL_Z_FRACS[2];
  const zFracs3 = RINGSAIL_Z_FRACS[3];
  const rFracs0 = RINGSAIL_R_FRACS[0];
  const rFracs1 = RINGSAIL_R_FRACS[1];
  const rFracs2 = RINGSAIL_R_FRACS[2];
  const rFracs3 = RINGSAIL_R_FRACS[3];
  for (let g = 0; g < gores; g++) {
    const ang = (g / gores) * Math.PI * 2;
    const ca = Math.cos(ang);
    const sa = Math.sin(ang);
    const goreColor = g % 2 === 0 ? PALETTE.chuteMainOrange : PALETTE.chuteMainWhite;
    const goreGlow = g % 2 === 0 ? 0.34 : 0.2;

    // Skirt point
    const r0 = canopyRadiusM * rFracs0;
    const d0 = riserLenM + domeHeightM * zFracs0;
    _v0[0] = attachPt[0] + splayAxis[0] * d0 + (_canopyU[0] * ca + _canopyV[0] * sa) * r0;
    _v0[1] = attachPt[1] + splayAxis[1] * d0 + (_canopyU[1] * ca + _canopyV[1] * sa) * r0;
    _v0[2] = attachPt[2] + splayAxis[2] * d0 + (_canopyU[2] * ca + _canopyV[2] * sa) * r0;

    // Shroud line from confluence to canopy skirt
    batch.pushSegment(_confluence, _v0, PALETTE.chuteRiser, 1.0, 0.1);

    // Lower sail rib (0 -> 1)
    const r1 = canopyRadiusM * rFracs1;
    const d1 = riserLenM + domeHeightM * zFracs1;
    _v1[0] = attachPt[0] + splayAxis[0] * d1 + (_canopyU[0] * ca + _canopyV[0] * sa) * r1;
    _v1[1] = attachPt[1] + splayAxis[1] * d1 + (_canopyU[1] * ca + _canopyV[1] * sa) * r1;
    _v1[2] = attachPt[2] + splayAxis[2] * d1 + (_canopyU[2] * ca + _canopyV[2] * sa) * r1;
    batch.pushSegment(_v0, _v1, goreColor, 1.35, goreGlow);

    // Upper sail rib (1 -> 2)
    const r2 = canopyRadiusM * rFracs2;
    const d2 = riserLenM + domeHeightM * zFracs2;
    _v2[0] = attachPt[0] + splayAxis[0] * d2 + (_canopyU[0] * ca + _canopyV[0] * sa) * r2;
    _v2[1] = attachPt[1] + splayAxis[1] * d2 + (_canopyU[1] * ca + _canopyV[1] * sa) * r2;
    _v2[2] = attachPt[2] + splayAxis[2] * d2 + (_canopyU[2] * ca + _canopyV[2] * sa) * r2;
    batch.pushSegment(_v1, _v2, goreColor, 1.3, goreGlow);

    // Crown vent rib (2 -> 3)
    const r3 = canopyRadiusM * rFracs3;
    const d3 = riserLenM + domeHeightM * zFracs3;
    _v3[0] = attachPt[0] + splayAxis[0] * d3 + (_canopyU[0] * ca + _canopyV[0] * sa) * r3;
    _v3[1] = attachPt[1] + splayAxis[1] * d3 + (_canopyU[1] * ca + _canopyV[1] * sa) * r3;
    _v3[2] = attachPt[2] + splayAxis[2] * d3 + (_canopyU[2] * ca + _canopyV[2] * sa) * r3;
    batch.pushSegment(_v2, _v3, goreColor, 1.25, goreGlow);
  }
}

/**
 * Push Apollo 11 **Earth Landing System (ELS) Parachutes** into `batch`:
 * - 2 conical ribbon **Drogue Parachutes** trailing from CM apex (`drogueFrac: 0 -> 1`)
 * - 3 large 25.4 m **Ringsail Main Parachutes** arranged in a non-overlapping 120° triad,
 *   authentically inflating from reefed cone (`0..0.45`) to full 25.4 m domes (`0.45..1.0`)!
 * - Collapses / cuts away cleanly when `splashedDown === true`.
 *
 * ZERO per-frame heap allocations!
 */
export function pushElsParachutes(
  batch: LineSegmentBatch,
  cmPos: Vec3,
  cmAtt: Quat,
  upDir: Vec3,
  drogueFrac: number,
  mainFrac: number,
  splashedDown: boolean,
  nowMs: number
): void {
  if (splashedDown) {
    return;
  }
  const dFrac = clamp(Number.isFinite(drogueFrac) ? drogueFrac : 0, 0, 1);
  const mFrac = clamp(Number.isFinite(mainFrac) ? mainFrac : 0, 0, 1);
  if (dFrac <= 0.01 && mFrac <= 0.01) {
    return;
  }

  const timeSec = (Number.isFinite(nowMs) ? nowMs : 0) * 0.001;

  // Parachute riser deck anchor at CM forward apex (`[0, 0, +2.34 m]` body)
  rotateQuatXYZInto(cmAtt, 0, 0, CM_REENTRY_GEOMETRY_CONSTANTS.cmChuteDeckZM, _v0);
  _chuteApex[0] = cmPos[0] + _v0[0];
  _chuteApex[1] = cmPos[1] + _v0[1];
  _chuteApex[2] = cmPos[2] + _v0[2];

  // Trailing / zenith suspension axis + gentle aerodynamic pendulum sway
  normalizeXYZInto(upDir[0], upDir[1], upDir[2], 0, 0, 1, _chuteAxis);
  buildOrthonormalBasisInto(_chuteAxis, _chuteU, _chuteV);
  const swayMag = 0.032 * Math.max(dFrac, mFrac);
  const swayU = swayMag * Math.sin(timeSec * 0.85);
  const swayV = swayMag * Math.cos(timeSec * 0.63);
  normalizeXYZInto(
    _chuteAxis[0] + _chuteU[0] * swayU + _chuteV[0] * swayV,
    _chuteAxis[1] + _chuteU[1] * swayU + _chuteV[1] * swayV,
    _chuteAxis[2] + _chuteU[2] * swayU + _chuteV[2] * swayV,
    0,
    0,
    1,
    _chuteAxis
  );
  buildOrthonormalBasisInto(_chuteAxis, _chuteU, _chuteV);

  // 1. Two Conical Ribbon Drogue Parachutes (cut away cleanly as mains disreef)
  const drogueFade = 1 - clamp((mFrac - 0.25) / 0.55, 0, 1);
  if (dFrac > 0.01 && drogueFade > 0.02) {
    const riserLen = 4.5 + 10.5 * dFrac;
    const canopyR = 0.35 + (CM_REENTRY_GEOMETRY_CONSTANTS.drogueRadiusM - 0.35) * dFrac;
    const canopyH = 0.7 + 1.8 * dFrac;
    const splayRad = 0.24 * (0.5 + 0.5 * dFrac); // ~14 deg symmetric separation
    const cosS = Math.cos(splayRad);
    const sinS = Math.sin(splayRad);

    for (let i = 0; i < 2; i++) {
      const sign = i === 0 ? 1 : -1;
      const flutter = 0.018 * Math.sin(timeSec * 2.4 + i * 2.1);
      normalizeXYZInto(
        _chuteAxis[0] * cosS + _chuteU[0] * (sign * sinS) + _chuteV[0] * flutter,
        _chuteAxis[1] * cosS + _chuteU[1] * (sign * sinS) + _chuteV[1] * flutter,
        _chuteAxis[2] * cosS + _chuteU[2] * (sign * sinS) + _chuteV[2] * flutter,
        0,
        0,
        1,
        _canopyAxis
      );
      pushSingleDrogueChute(batch, _chuteApex, _canopyAxis, riserLen, canopyR, canopyH, drogueFade);
    }
  }

  // 2. Three 25.4 m Ringsail Main Parachutes (120 deg triad with authentic 2-stage reefing!)
  if (mFrac > 0.01) {
    // Reefed stage (0..0.45): risers pay out cleanly while skirts remain narrow reefed cones
    // Disreef stage (0.45..1.0): canopies bloom to full 25.4 m diameter (12.7 m radius)
    const reefT = clamp(mFrac / 0.45, 0, 1);
    const disreefT = clamp((mFrac - 0.45) / 0.55, 0, 1);
    const smoothDisreef = disreefT * disreefT * (3 - 2 * disreefT);

    const riserLen = 8.0 + 21.0 * reefT + 5.0 * smoothDisreef; // 8 m -> 34 m
    const canopyR =
      1.2 + 3.0 * reefT + (CM_REENTRY_GEOMETRY_CONSTANTS.mainChuteRadiusM - 4.2) * smoothDisreef;
    const domeH = 2.6 + 2.8 * reefT + 3.6 * smoothDisreef; // ~9 m tall domed Ringsail
    // 26 deg triad splay at full disreef guarantees 25.8 m center spacing > 25.4 m diameter!
    const splayRad = 0.22 + 0.24 * smoothDisreef;
    const cosS = Math.cos(splayRad);
    const sinS = Math.sin(splayRad);

    for (let i = 0; i < 3; i++) {
      const triadAng = (i / 3) * Math.PI * 2 + 0.35;
      const ca = Math.cos(triadAng);
      const sa = Math.sin(triadAng);
      const breathe = 1 + 0.018 * Math.sin(timeSec * 1.45 + i * 2.09);

      normalizeXYZInto(
        _chuteAxis[0] * cosS + (_chuteU[0] * ca + _chuteV[0] * sa) * sinS,
        _chuteAxis[1] * cosS + (_chuteU[1] * ca + _chuteV[1] * sa) * sinS,
        _chuteAxis[2] * cosS + (_chuteU[2] * ca + _chuteV[2] * sa) * sinS,
        0,
        0,
        1,
        _canopyAxis
      );

      pushSingleRingsailChute(batch, _chuteApex, _canopyAxis, riserLen, canopyR * breathe, domeH);
    }
  }
}

// ============================================================================
// 5. PACIFIC OCEAN RECOVERY ZONE, EARTH OCCLUDER & USS HORNET (CV-12)
// ============================================================================

/** Transform a local ship point `(xStarboard, yBow, zUp)` into `EARTH_RECOVERY_ENU`. */
function hornetWorldPt(xStbd: number, yBow: number, zUp: number): Vec3 {
  const [hx, hy] = CM_REENTRY_GEOMETRY_CONSTANTS.hornetPositionEnuM;
  const hdg = CM_REENTRY_GEOMETRY_CONSTANTS.hornetHeadingRad;
  const sinH = Math.sin(hdg);
  const cosH = Math.cos(hdg);
  // Bow direction = [sinH, cosH], Starboard direction = [cosH, -sinH]
  const wx = hx + xStbd * cosH + yBow * sinH;
  const wy = hy - xStbd * sinH + yBow * cosH;
  const wz = sphericalCurvatureDropM(wx, wy, EARTH_RADIUS) + zUp;
  return [wx, wy, wz];
}

/**
 * Append procedural Chimera wireframe & solid occluder silhouette of
 * **USS Hornet (`CV-12`)**, Essex-class SCB-125 angled-deck aircraft carrier
 * positioned ~443 m ENE of the `[0, 0, 0]` Pacific splashdown beacon.
 */
function appendUssHornetCarrier(batch: LineSegmentBatch, occluder: SolidMeshBuilder): void {
  const deckZ = CM_REENTRY_GEOMETRY_CONSTANTS.hornetDeckHeightM; // 16.5 m

  // 1. Waterline Hull Outline (length 262 m, beam 28.5 m, tapered bow & transom stern)
  const hullWaterline: Vec3[] = [
    hornetWorldPt(0, 132, 0.2), // Bow stem
    hornetWorldPt(11.5, 96, 0.2),
    hornetWorldPt(14.2, 42, 0.2),
    hornetWorldPt(14.2, -78, 0.2),
    hornetWorldPt(11.0, -124, 0.2),
    hornetWorldPt(-11.0, -124, 0.2),
    hornetWorldPt(-14.2, -78, 0.2),
    hornetWorldPt(-14.2, 42, 0.2),
    hornetWorldPt(-11.5, 96, 0.2),
  ];

  // Hangar-deck hull flare (z = 11.5 m)
  const hullHangar: Vec3[] = [
    hornetWorldPt(0, 136, 11.5),
    hornetWorldPt(13.5, 98, 11.5),
    hornetWorldPt(15.6, 42, 11.5),
    hornetWorldPt(15.6, -78, 11.5),
    hornetWorldPt(13.0, -128, 11.5),
    hornetWorldPt(-13.0, -128, 11.5),
    hornetWorldPt(-15.6, -78, 11.5),
    hornetWorldPt(-15.6, 42, 11.5),
    hornetWorldPt(-13.5, 98, 11.5),
  ];

  batch.pushPolyline(hullWaterline, PALETTE.hornetHull, 1.45, 0.15, true);
  batch.pushPolyline(hullHangar, PALETTE.hornetHull, 1.35, 0.12, true);
  for (let i = 0; i < hullWaterline.length; i++) {
    batch.pushSegment(hullWaterline[i], hullHangar[i], PALETTE.hornetHull, 1.15, 0.08);
  }
  // Solid hull occluder prism so Pacific Ocean grid never bleeds through USS Hornet!
  occluder.addClosedPrism(hullWaterline, hullHangar);

  // 2. Iconic Essex-Class Angled Flight Deck (272 m length, cantilevered port angled runway)
  const flightDeck: Vec3[] = [
    hornetWorldPt(-12.5, 136, deckZ), // Forward port bow corner
    hornetWorldPt(12.5, 136, deckZ), // Forward starboard bow corner
    hornetWorldPt(18.5, 72, deckZ), // Starboard catwalk
    hornetWorldPt(19.5, -96, deckZ), // Starboard quarter
    hornetWorldPt(15.5, -136, deckZ), // Stern starboard
    hornetWorldPt(-15.5, -136, deckZ), // Stern port
    hornetWorldPt(-26.5, -44, deckZ), // Angled-deck port sponson aft
    hornetWorldPt(-24.0, 44, deckZ), // Angled-deck port overhang forward
    hornetWorldPt(-16.5, 86, deckZ), // Bow transition
  ];
  batch.pushPolyline(flightDeck, PALETTE.hornetDeck, 1.85, 0.3, true);

  // Split flight deck occluder into two strictly convex prisms so fan triangulation is exact:
  // (a) Main axial flight deck hull prism, (b) Cantilevered port angled-deck sponson prism
  const mainDeckTop: Vec3[] = [
    hornetWorldPt(-12.5, 136, deckZ),
    hornetWorldPt(12.5, 136, deckZ),
    hornetWorldPt(18.5, 72, deckZ),
    hornetWorldPt(19.5, -96, deckZ),
    hornetWorldPt(15.5, -136, deckZ),
    hornetWorldPt(-15.5, -136, deckZ),
    hornetWorldPt(-16.5, 86, deckZ),
  ];
  const mainDeckBot: Vec3[] = mainDeckTop.map(([x, y, z]) => [x, y, z - 2.2]);
  occluder.addClosedPrism(mainDeckBot, mainDeckTop);

  const angledDeckTop: Vec3[] = [
    hornetWorldPt(-16.5, 86, deckZ),
    hornetWorldPt(-15.5, -136, deckZ),
    hornetWorldPt(-26.5, -44, deckZ),
    hornetWorldPt(-24.0, 44, deckZ),
  ];
  const angledDeckBot: Vec3[] = angledDeckTop.map(([x, y, z]) => [x, y, z - 2.2]);
  occluder.addClosedPrism(angledDeckBot, angledDeckTop);

  // Structural deck support stanchions down to hangar hull
  for (const [sx, sy] of [
    [15, 80],
    [16, 0],
    [15, -80],
    [-15, 80],
    [-16, -80],
    [-22, 0],
  ] as const) {
    batch.pushSegment(
      hornetWorldPt(sx * 0.85, sy, 11.5),
      hornetWorldPt(sx, sy, deckZ),
      PALETTE.hornetHull,
      1.05,
      0.08
    );
  }

  // Axial bow catapult tracks (2 forward tracks)
  batch.pushSegment(
    hornetWorldPt(-5.2, 50, deckZ + 0.15),
    hornetWorldPt(-5.2, 132, deckZ + 0.15),
    PALETTE.hornetDeckAccent,
    1.35,
    0.32
  );
  batch.pushSegment(
    hornetWorldPt(4.8, 50, deckZ + 0.15),
    hornetWorldPt(4.8, 132, deckZ + 0.15),
    PALETTE.hornetDeckAccent,
    1.35,
    0.32
  );

  // Angled landing deck centerline & edge markings (canted ~10.5 deg to port)
  batch.pushSegment(
    hornetWorldPt(3.5, -130, deckZ + 0.15),
    hornetWorldPt(-19.5, 42, deckZ + 0.15),
    PALETTE.hornetDeckAccent,
    1.55,
    0.45
  );
  // 4 arresting-wire transverse bars across aft landing area
  for (const ay of [-114, -104, -94, -84]) {
    batch.pushSegment(
      hornetWorldPt(-12.5, ay, deckZ + 0.15),
      hornetWorldPt(13.5, ay, deckZ + 0.15),
      PALETTE.hornetDeck,
      1.1,
      0.2
    );
  }

  // Recovery helicopter landing pad ring on aft deck ("H" beacon for Sea King recovery choppers!)
  const heloCenter = hornetWorldPt(2.0, -56, deckZ + 0.18);
  batch.pushCircle(heloCenter, [1, 0, 0], [0, 1, 0], 7.5, 16, PALETTE.hornetBeacon, 1.4, 0.55);

  // 3. Starboard Island Superstructure, Funnel & Radar Mast (`x = +11..+18.5 m`, `y = -18..+28 m`)
  const islandBot: Vec3[] = [
    hornetWorldPt(11.2, 24, deckZ),
    hornetWorldPt(18.2, 24, deckZ),
    hornetWorldPt(18.2, -22, deckZ),
    hornetWorldPt(11.2, -22, deckZ),
  ];
  const islandBridge: Vec3[] = [
    hornetWorldPt(11.6, 20, deckZ + 14.5),
    hornetWorldPt(17.8, 20, deckZ + 14.5),
    hornetWorldPt(17.8, -18, deckZ + 14.5),
    hornetWorldPt(11.6, -18, deckZ + 14.5),
  ];
  batch.pushPolyline(islandBot, PALETTE.hornetDeck, 1.45, 0.2, true);
  batch.pushPolyline(islandBridge, PALETTE.hornetDeck, 1.5, 0.25, true);
  for (let i = 0; i < 4; i++) {
    batch.pushSegment(islandBot[i], islandBridge[i], PALETTE.hornetDeck, 1.35, 0.2);
  }
  occluder.addClosedPrism(islandBot, islandBridge);

  // Pri-Fly navigation bridge tier & raked exhaust funnel stack
  const funnelBot: Vec3[] = [
    hornetWorldPt(12.2, 2, deckZ + 14.5),
    hornetWorldPt(17.2, 2, deckZ + 14.5),
    hornetWorldPt(17.2, -14, deckZ + 14.5),
    hornetWorldPt(12.2, -14, deckZ + 14.5),
  ];
  const funnelTop: Vec3[] = [
    hornetWorldPt(12.6, 0, deckZ + 24.0),
    hornetWorldPt(16.8, 0, deckZ + 24.0),
    hornetWorldPt(16.8, -15.5, deckZ + 24.0),
    hornetWorldPt(12.6, -15.5, deckZ + 24.0),
  ];
  batch.pushPolyline(funnelTop, PALETTE.hornetDeckAccent, 1.45, 0.28, true);
  for (let i = 0; i < 4; i++) {
    batch.pushSegment(funnelBot[i], funnelTop[i], PALETTE.hornetHull, 1.2, 0.15);
  }

  // Forward Tripod Radar Mast & Air-Search Radar Dish (top at z = ~50 m)
  const mastBase = hornetWorldPt(14.7, 11, deckZ + 14.5);
  const mastTop = hornetWorldPt(14.7, 9, deckZ + 34.0);
  batch.pushSegment(mastBase, mastTop, PALETTE.hornetDeck, 1.55, 0.35);
  batch.pushSegment(hornetWorldPt(12.0, 17, deckZ + 14.5), mastTop, PALETTE.hornetHull, 1.1, 0.15);
  batch.pushSegment(hornetWorldPt(17.4, 17, deckZ + 14.5), mastTop, PALETTE.hornetHull, 1.1, 0.15);
  // Radar cross-arm & glowing search beacon
  batch.pushSegment(
    hornetWorldPt(9.5, 9, deckZ + 27.5),
    hornetWorldPt(19.9, 9, deckZ + 27.5),
    PALETTE.hornetDeck,
    1.3,
    0.35
  );
  batch.pushCircle(mastTop, [1, 0, 0], [0, 1, 0], 1.8, 10, PALETTE.hornetBeacon, 1.5, 0.85);

  // 4. Subtle Pacific Bow & Stern Wake V-Streaks trailing behind USS Hornet
  for (const sign of [-1, 1] as const) {
    batch.pushPolyline(
      [
        hornetWorldPt(sign * 3, 134, 0.15),
        hornetWorldPt(sign * 22, 40, 0.15),
        hornetWorldPt(sign * 38, -135, 0.15),
        hornetWorldPt(sign * 64, -270, 0.15),
      ],
      withAlpha(PALETTE.pacificWaveCrest, 0.48),
      1.15,
      0.18,
      false
    );
  }
}

/**
 * Build the static & cacheable **Pacific Ocean Recovery Zone** Chimera wireframe
 * and watertight curved Earth matte-void solid occluder (`EARTH_RECOVERY_ENU`):
 * - Curved Earth solid sphere-cap occluder (`0°..93°` central angle, `R = EARTH_RADIUS - 36 m`)
 *   so deep-space stars NEVER leak beneath Earth's horizon at any altitude (`0 m..122 km`)!
 * - Wide curved Earth oceanic horizon rings & meridians visible from high altitude (`> 15 km`)
 * - Crisp near-field Pacific Ocean wireframe coordinate & subtle wave grid (`±3.6 km`)
 * - Glowing **Pacific Splashdown Target Beacon & concentric recovery rings** at `[0, 0, 0]`
 * - Procedural Chimera wireframe silhouette of **USS Hornet (`CV-12`)** at `[420, 140, 0]`!
 */
export function buildPacificRecoveryGeometry(
  batch: LineSegmentBatch,
  occluder: SolidMeshBuilder
): void {
  const rOcc = CM_REENTRY_GEOMETRY_CONSTANTS.pacificOccluderRadiusM;

  // =========================================================================
  // 1. WATERTIGHT CURVED EARTH SPHERE-CAP SOLID OCCLUDER (0°..93° CENTRAL ANGLE)
  // =========================================================================
  const centerIdx = occluder.addVertex(0, 0, rOcc - EARTH_RADIUS);
  const ringAnglesRad = [
    0.0004, 0.0012, 0.0035, 0.009, 0.02, 0.038, 0.06, 0.1, 0.14, 0.18, 0.22, 0.26, 0.3, 0.34, 0.38,
    0.42, 0.46, 0.5, 0.54, 0.59, 0.64, 0.69, 0.74, 0.79, 0.84, 0.89, 0.94, 0.99, 1.04, 1.09, 1.14,
    1.19, 1.24, 1.29, 1.34, 1.39, 1.44, 1.49, 1.54, 1.59, 1.62,
  ];
  const azSegs = 72;
  const ringStartIndices: number[] = [];

  for (let rIdx = 0; rIdx < ringAnglesRad.length; rIdx++) {
    const theta = ringAnglesRad[rIdx];
    const sinT = Math.sin(theta);
    const cosT = Math.cos(theta);
    const startIdx = centerIdx + 1 + rIdx * azSegs;
    ringStartIndices.push(startIdx);

    for (let s = 0; s < azSegs; s++) {
      const a = (s / azSegs) * Math.PI * 2;
      occluder.addVertex(
        rOcc * sinT * Math.cos(a),
        rOcc * sinT * Math.sin(a),
        rOcc * cosT - EARTH_RADIUS
      );
    }
  }

  const firstRing = ringStartIndices[0];
  for (let s = 0; s < azSegs; s++) {
    const next = (s + 1) % azSegs;
    occluder.addTriangle(centerIdx, firstRing + s, firstRing + next);
  }
  for (let rIdx = 0; rIdx < ringAnglesRad.length - 1; rIdx++) {
    const r0 = ringStartIndices[rIdx];
    const r1 = ringStartIndices[rIdx + 1];
    for (let s = 0; s < azSegs; s++) {
      const next = (s + 1) % azSegs;
      occluder.addQuad(r0 + s, r1 + s, r1 + next, r0 + next);
    }
  }

  // =========================================================================
  // 2. WIDE CURVED EARTH OCEANIC HORIZON GRID (15 km .. 1,200 km RADIUS)
  //    Subdivided to fine chords (wideSegs=216, radialSamples=96) so midpoint
  //    sagitta stays strictly < 24 m < 36 m above the solid Earth occluder!
  // =========================================================================
  const wideRadiiM = [15_000, 40_000, 90_000, 180_000, 340_000, 560_000, 860_000, 1_200_000];
  const wideSegs = 216;
  for (let wIdx = 0; wIdx < wideRadiiM.length; wIdx++) {
    const radM = wideRadiiM[wIdx];
    const t = wIdx / (wideRadiiM.length - 1);
    const col: Rgba = [
      PALETTE.pacificOceanNear[0] * (1 - t) + PALETTE.pacificOceanFar[0] * t,
      PALETTE.pacificOceanNear[1] * (1 - t) + PALETTE.pacificOceanFar[1] * t,
      PALETTE.pacificOceanNear[2] * (1 - t) + PALETTE.pacificOceanFar[2] * t,
      PALETTE.pacificOceanNear[3] * (1 - t) + PALETTE.pacificOceanFar[3] * t,
    ];
    const theta = radM / EARTH_RADIUS;
    const rRing = EARTH_RADIUS * Math.sin(theta);
    const zRing = EARTH_RADIUS * Math.cos(theta) - EARTH_RADIUS;
    batch.pushCircle([0, 0, zRing], [1, 0, 0], [0, 1, 0], rRing, wideSegs, col, 1.05 - t * 0.25, 0);
  }

  // 16 curved oceanic azimuth radials spanning 4 km -> 1,200 km
  const radialSamples = 96;
  for (let k = 0; k < 16; k++) {
    const a = (k / 16) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const isCardinal = k % 4 === 0;
    let prev: Vec3 | null = null;
    for (let s = 0; s <= radialSamples; s++) {
      const f = s / radialSamples;
      const distM = 4_000 + f * f * 1_196_000;
      const theta = distM / EARTH_RADIUS;
      const cur: Vec3 = [
        EARTH_RADIUS * Math.sin(theta) * ca,
        EARTH_RADIUS * Math.sin(theta) * sa,
        EARTH_RADIUS * Math.cos(theta) - EARTH_RADIUS,
      ];
      if (prev) {
        const col: Rgba = [
          PALETTE.pacificOceanNear[0] * (1 - f) + PALETTE.pacificOceanFar[0] * f,
          PALETTE.pacificOceanNear[1] * (1 - f) + PALETTE.pacificOceanFar[1] * f,
          PALETTE.pacificOceanNear[2] * (1 - f) + PALETTE.pacificOceanFar[2] * f,
          (isCardinal ? 0.65 : 0.45) * (1 - f * 0.68),
        ];
        batch.pushSegment(prev, cur, col, isCardinal ? 1.15 : 0.85, 0);
      }
      prev = cur;
    }
  }

  // =========================================================================
  // 3. NEAR-FIELD PACIFIC OCEAN WIREFRAME COORDINATE & WAVE GRID (±3,600 m)
  // =========================================================================
  const gridHalfSpan = 3_600;
  const gridStep = 300;
  const subStep = 300;

  for (let g = -gridHalfSpan; g <= gridHalfSpan; g += gridStep) {
    const isMajor = Math.abs(g) % 900 === 0;
    const distNorm = Math.abs(g) / gridHalfSpan;
    const col: Rgba = [
      PALETTE.pacificOceanNear[0] * (1 - distNorm * 0.45),
      PALETTE.pacificOceanNear[1] * (1 - distNorm * 0.45),
      PALETTE.pacificOceanNear[2] * (1 - distNorm * 0.45),
      (isMajor ? 0.56 : 0.34) * (1 - distNorm * 0.42),
    ];
    const width = isMajor ? 1.1 : 0.8;

    // East-West line at y = g
    let prevX: Vec3 | null = null;
    for (let x = -gridHalfSpan; x <= gridHalfSpan; x += subStep) {
      const z = sphericalCurvatureDropM(x, g, EARTH_RADIUS);
      const cur: Vec3 = [x, g, z];
      if (prevX) {
        batch.pushSegment(prevX, cur, col, width, 0);
      }
      prevX = cur;
    }

    // North-South line at x = g
    let prevY: Vec3 | null = null;
    for (let y = -gridHalfSpan; y <= gridHalfSpan; y += subStep) {
      const z = sphericalCurvatureDropM(g, y, EARTH_RADIUS);
      const cur: Vec3 = [g, y, z];
      if (prevY) {
        batch.pushSegment(prevY, cur, col, width, 0);
      }
      prevY = cur;
    }
  }

  // Fine inner splashdown sea-surface mesh (±600 m at 75 m spacing + gentle Pacific swell crests)
  for (let g = -600; g <= 600; g += 150) {
    if (g % 300 === 0) {
      continue; // Already drawn above
    }
    const ptsE: Vec3[] = [];
    const ptsN: Vec3[] = [];
    for (let s = -600; s <= 600; s += 150) {
      ptsE.push([s, g, sphericalCurvatureDropM(s, g, EARTH_RADIUS)]);
      ptsN.push([g, s, sphericalCurvatureDropM(g, s, EARTH_RADIUS)]);
    }
    batch.pushPolyline(ptsE, withAlpha(PALETTE.pacificOceanNear, 0.28), 0.78, 0, false);
    batch.pushPolyline(ptsN, withAlpha(PALETTE.pacificOceanNear, 0.28), 0.78, 0, false);
  }

  // Stylized Pacific Ocean trade-wind swell crests (gentle sinusoidal wave arcs near recovery zone)
  for (let w = -5; w <= 5; w++) {
    const baseY = w * 140;
    const pts: Vec3[] = [];
    for (let i = 0; i <= 12; i++) {
      const x = -900 + i * 150 + (w % 2) * 55;
      const y = baseY + Math.sin(i * 0.9 + w * 0.7) * 18;
      const waveZ = 0.25 + 0.18 * Math.cos(i * 1.1 + w);
      pts.push([x, y, sphericalCurvatureDropM(x, y, EARTH_RADIUS) + waveZ]);
    }
    batch.pushPolyline(pts, withAlpha(PALETTE.pacificWaveCrest, 0.36), 0.95, 0.12, false);
  }

  // =========================================================================
  // 4. GLOWING PACIFIC SPLASHDOWN TARGET BEACON & CONCENTRIC RECOVERY RINGS
  // =========================================================================
  const recoveryRings: readonly { r: number; col: Rgba; width: number; glow: number }[] = [
    { r: 25, col: PALETTE.hornetBeacon, width: 1.85, glow: 0.9 },
    { r: 100, col: PALETTE.hornetBeacon, width: 1.55, glow: 0.65 },
    { r: 250, col: withAlpha(PALETTE.hornetBeacon, 0.78), width: 1.35, glow: 0.42 },
    { r: 500, col: withAlpha(PALETTE.pacificWaveCrest, 0.72), width: 1.25, glow: 0.3 },
    { r: 1_000, col: withAlpha(PALETTE.pacificWaveCrest, 0.58), width: 1.15, glow: 0.2 },
    { r: 2_500, col: withAlpha(PALETTE.pacificOceanNear, 0.64), width: 1.1, glow: 0.12 },
  ];
  for (const ring of recoveryRings) {
    const zDrop = sphericalCurvatureDropM(ring.r, 0, EARTH_RADIUS) + 0.18;
    batch.pushCircle(
      [0, 0, zDrop],
      [1, 0, 0],
      [0, 1, 0],
      ring.r,
      40,
      ring.col,
      ring.width,
      ring.glow
    );
  }
  // Crisp recovery bullseye crosshair at `[0, 0, 0]`
  batch.pushHorizontalCrosshair([0, 0, 0.22], 10, 140, PALETTE.hornetBeacon, 1.55, 0.78);
  batch.pushSegment([0, 0, 0.2], [0, 0, 18], PALETTE.hornetBeacon, 1.65, 0.85);

  // =========================================================================
  // 5. USS HORNET (CV-12) AIRCRAFT CARRIER SILHOUETTE AT `[420, 140, 0]`
  // =========================================================================
  appendUssHornetCarrier(batch, occluder);
}

let cachedPacificRecoveryGeo: PacificRecoveryGeometry | null = null;

/** Build & cache the static Pacific Ocean Recovery Zone + USS Hornet (CV-12) geometry. */
export function getCachedPacificRecoveryGeometry(): PacificRecoveryGeometry {
  if (!cachedPacificRecoveryGeo) {
    const batch = new LineSegmentBatch(4096);
    const occ = new SolidMeshBuilder();
    buildPacificRecoveryGeometry(batch, occ);
    cachedPacificRecoveryGeo = {
      originEnuM: [0, 0, 0],
      wireframe: batch,
      occluder: occ.build(),
    };
  }
  return cachedPacificRecoveryGeo;
}

// ============================================================================
// 6. HIGH-ALTITUDE CURVED EARTH ATMOSPHERIC HORIZON & LIMB BAND (ENU REENTRY)
// ============================================================================

/**
 * Append dynamic camera-relative curved Earth atmospheric horizon limb glow &
 * subtle atmospheric altitude reference bands (`12 km` Tropopause, `50 km`
 * Stratopause, `100 km` Kármán Line, `121.92 km` Entry Interface) for
 * `EARTH_RECOVERY_ENU` atmospheric reentry.
 */
export function appendPacificAtmosphericHorizon(
  batch: LineSegmentBatch,
  vehiclePosEnuM: Vec3,
  cameraPosEnuM: Vec3
): void {
  const camR = Math.hypot(cameraPosEnuM[0], cameraPosEnuM[1], cameraPosEnuM[2] + EARTH_RADIUS);
  const camAlt = Math.max(25, camR - EARTH_RADIUS);
  const nCam = evaluateEarthLocalUpEnu(cameraPosEnuM);
  const refAxis: Vec3 = Math.abs(nCam[2]) < 0.9 ? [0, 0, 1] : [0, 1, 0];
  const uCam = vec3Normalize(vec3Cross(refAxis, nCam));
  const vCam = vec3Cross(nCam, uCam);

  // 1. Exact geometric curved Earth horizon limb band (cyan-blue atmospheric glow!)
  const cosH = clamp(EARTH_RADIUS / Math.max(EARTH_RADIUS + 25, camR), 0.2, 0.999999);
  const thetaH = Math.acos(cosH);
  const sinH = Math.sin(thetaH);
  const limbRadius = EARTH_RADIUS + clamp(camAlt * 0.015, 45, 3_500);
  const limbSegs = 72;

  let prevLimb: Vec3Mut | null = null;
  for (let i = 0; i <= limbSegs; i++) {
    const a = (i / limbSegs) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const ux = cosH * nCam[0] + sinH * (ca * uCam[0] + sa * vCam[0]);
    const uy = cosH * nCam[1] + sinH * (ca * uCam[1] + sa * vCam[1]);
    const uz = cosH * nCam[2] + sinH * (ca * uCam[2] + sa * vCam[2]);
    const worldPt: Vec3 = [limbRadius * ux, limbRadius * uy, limbRadius * uz - EARTH_RADIUS];
    const rel = worldToCameraRelative(worldPt, cameraPosEnuM);
    if (prevLimb) {
      batch.pushSegment(prevLimb, rel, PALETTE.earthLimbGlow, 1.5, 0.5);
    }
    prevLimb = rel;
  }

  // 2. High-altitude atmospheric shell arcs (> 15 km altitude): 12 km / 50 km / 100 km / 121.92 km EI
  const vehAlt =
    Math.hypot(vehiclePosEnuM[0], vehiclePosEnuM[1], vehiclePosEnuM[2] + EARTH_RADIUS) -
    EARTH_RADIUS;
  if (vehAlt > 15_000 || camAlt > 15_000) {
    const horizDist = Math.hypot(vehiclePosEnuM[0], vehiclePosEnuM[1]);
    const azRad =
      horizDist > 100 ? Math.atan2(-vehiclePosEnuM[0], -vehiclePosEnuM[1]) : Math.PI * 0.5;
    const dirE = Math.sin(azRad);
    const dirN = Math.cos(azRad);
    const centerArc = -horizDist * 0.5;
    const halfSpan = clamp(550_000 + camAlt * 5.5, 550_000, 1_500_000);
    const startArc = centerArc - halfSpan;
    const endArc = centerArc + halfSpan;

    const bands: readonly {
      altM: number;
      color: Rgba;
      width: number;
      glow: number;
      dashed: boolean;
    }[] = [
      { altM: 12_000, color: PALETTE.earthAtmoTropo, width: 1.0, glow: 0.16, dashed: false },
      { altM: 50_000, color: PALETTE.earthAtmoStrato, width: 1.1, glow: 0.2, dashed: false },
      { altM: 100_000, color: PALETTE.earthAtmoKarman, width: 1.25, glow: 0.3, dashed: true },
      {
        altM: CM_REENTRY_SPEC.entryInterfaceAltM,
        color: PALETTE.earthLimbGlow,
        width: 1.4,
        glow: 0.42,
        dashed: true,
      },
    ];

    const samples = 44;
    for (const band of bands) {
      const pts: Vec3[] = [];
      const rBand = EARTH_RADIUS + band.altM;
      for (let i = 0; i <= samples; i++) {
        const arcM = startArc + ((endArc - startArc) * i) / samples;
        const th = arcM / EARTH_RADIUS;
        const wp: Vec3 = [
          rBand * Math.sin(th) * dirE,
          rBand * Math.sin(th) * dirN,
          rBand * Math.cos(th) - EARTH_RADIUS,
        ];
        pts.push(worldToCameraRelative(wp, cameraPosEnuM));
      }
      if (band.dashed) {
        batch.pushDashedPolyline(pts, band.color, band.width, band.glow, 32_000, 22_000);
      } else {
        batch.pushPolyline(pts, band.color, band.width, band.glow, false);
      }
    }
  }
}

// ============================================================================
// 7. STAGE 5 AJ10-137 SPS VACUUM PLUME & 16-JET SM / 12-JET CM RCS PLUMES
// ============================================================================

/**
 * Push live Stage 5 **AJ10-137 SPS vacuum expansion plume** (during `TEI_BURN`
 * or `MCC_RETURN_BURN`) into `plumeBatch` using camera-relative coordinates.
 */
export function pushReentrySpsPlume(
  plumeBatch: LineSegmentBatch,
  structOriginRef: Vec3,
  att: Quat,
  cameraPosRef: Vec3,
  thrustFrac: number,
  nowMs: number
): void {
  const frac = clamp(Number.isFinite(thrustFrac) ? thrustFrac : 1, 0.25, 1);
  const timeSec = (Number.isFinite(nowMs) ? nowMs : 0) * 0.001;
  const c = CSM_GEOMETRY_CONSTANTS;
  const exitBodyZ = c.spsGimbalPivotZM - c.spsNozzleLengthM;

  rotateQuatXYZInto(att, 0, 0, exitBodyZ, _v0);
  _exitRel[0] = structOriginRef[0] - cameraPosRef[0] + _v0[0];
  _exitRel[1] = structOriginRef[1] - cameraPosRef[1] + _v0[1];
  _exitRel[2] = structOriginRef[2] - cameraPosRef[2] + _v0[2];
  rotateQuatXYZInto(att, 0, 0, -1, _flowDir);
  buildOrthonormalBasisInto(_flowDir, _basisU, _basisV);

  const pulse = 1 + 0.045 * Math.sin(timeSec * 36) + 0.025 * Math.cos(timeSec * 57);
  const maxLenM = (16.5 + 8.5 * frac) * pulse;
  const exitR = c.spsExitRadiusM * 0.92;
  const ribs = 10;

  for (let rIdx = 0; rIdx < SPS_RING_FRACS.length; rIdx++) {
    const f = SPS_RING_FRACS[rIdx];
    const dist = f * maxLenM;
    _ringCenter[0] = _exitRel[0] + _flowDir[0] * dist;
    _ringCenter[1] = _exitRel[1] + _flowDir[1] * dist;
    _ringCenter[2] = _exitRel[2] + _flowDir[2] * dist;
    const outerR = exitR * (1.0 + 3.8 * Math.pow(f, 0.84));
    const alphaOuter = clamp(1 - f * 0.74, 0.14, 0.96);
    lerpRgbaInto(
      rIdx <= 1 ? PALETTE.spsPlumeInner : PALETTE.spsPlumeOuter,
      rIdx <= 1 ? PALETTE.spsPlumeInner : PALETTE.spsPlumeOuter,
      0,
      alphaOuter,
      _colScratch
    );
    const glow = clamp(1.0 - f * 0.42, 0.35, 1.0);
    pushCircleZeroAlloc(
      plumeBatch,
      _ringCenter,
      _basisU,
      _basisV,
      outerR,
      18,
      _colScratch,
      2.0 - f * 0.55,
      glow
    );

    if (f <= 0.72) {
      const wave = 0.74 + 0.26 * Math.abs(Math.sin(f * Math.PI * 2.4 - timeSec * 14));
      const coreR = Math.max(0.14, exitR * (0.64 - 0.42 * f) * wave);
      lerpRgbaInto(
        PALETTE.spsPlumeCore,
        PALETTE.spsPlumeCore,
        0,
        clamp(1 - f * 0.82, 0.22, 1.0),
        _colScratch2
      );
      pushCircleZeroAlloc(
        plumeBatch,
        _ringCenter,
        _basisU,
        _basisV,
        coreR,
        14,
        _colScratch2,
        1.95,
        1.0
      );
    }

    for (let k = 0; k < ribs; k++) {
      const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.38;
      const ca = Math.cos(ang);
      const sa = Math.sin(ang);
      const cur = _curRingPts[k];
      cur[0] = _ringCenter[0] + (_basisU[0] * ca + _basisV[0] * sa) * outerR;
      cur[1] = _ringCenter[1] + (_basisU[1] * ca + _basisV[1] * sa) * outerR;
      cur[2] = _ringCenter[2] + (_basisU[2] * ca + _basisV[2] * sa) * outerR;

      if (rIdx === 0) {
        _v0[0] = _exitRel[0] + (_basisU[0] * ca + _basisV[0] * sa) * exitR;
        _v0[1] = _exitRel[1] + (_basisU[1] * ca + _basisV[1] * sa) * exitR;
        _v0[2] = _exitRel[2] + (_basisU[2] * ca + _basisV[2] * sa) * exitR;
        plumeBatch.pushSegment(_v0, cur, _colScratch, 1.5, glow);
      } else {
        plumeBatch.pushSegment(_prevRingPts[k], cur, _colScratch, 1.25, glow * 0.88);
      }
    }
    for (let k = 0; k < ribs; k++) {
      _prevRingPts[k][0] = _curRingPts[k][0];
      _prevRingPts[k][1] = _curRingPts[k][1];
      _prevRingPts[k][2] = _curRingPts[k][2];
    }
  }

  _v1[0] = _exitRel[0] + _flowDir[0] * (maxLenM * 0.65);
  _v1[1] = _exitRel[1] + _flowDir[1] * (maxLenM * 0.65);
  _v1[2] = _exitRel[2] + _flowDir[2] * (maxLenM * 0.65);
  plumeBatch.pushSegment(_exitRel, _v1, PALETTE.spsPlumeCore, 2.5, 1.0);
}

/**
 * Push live 16-jet SM RCS or 12-jet CM RCS vernier thruster plumes into `plumeBatch`
 * with ZERO per-frame heap allocations!
 */
export function pushReentryRcsPlumes(
  plumeBatch: LineSegmentBatch,
  rcsJets: readonly RcsJetState[],
  structOriginRef: Vec3,
  att: Quat,
  cameraPosRef: Vec3,
  isCmSolo: boolean,
  nowMs: number
): void {
  const timeSec = (Number.isFinite(nowMs) ? nowMs : 0) * 0.001;
  for (let i = 0; i < rcsJets.length; i++) {
    const jet = rcsJets[i];
    const intensity = jet.firing ? Math.max(0.75, jet.dutyCycle) : jet.dutyCycle;
    if (intensity <= 0.03) {
      continue;
    }

    const exX = -jet.forceDirBody[0];
    const exY = -jet.forceDirBody[1];
    const exZ = -jet.forceDirBody[2];

    const radialNorm = Math.hypot(jet.positionBodyM[0], jet.positionBodyM[1]);
    const radialPush = !isCmSolo && radialNorm > 0.1 ? 0.12 / radialNorm : 0.04;
    const tipPush = isCmSolo ? 0.08 : 0.32;
    const localX = jet.positionBodyM[0] * (1 + radialPush) + exX * tipPush;
    const localY = jet.positionBodyM[1] * (1 + radialPush) + exY * tipPush;
    const localZ = jet.positionBodyM[2] + exZ * tipPush;

    rotateQuatXYZInto(att, localX, localY, localZ, _v0);
    _rcsRoot[0] = structOriginRef[0] - cameraPosRef[0] + _v0[0];
    _rcsRoot[1] = structOriginRef[1] - cameraPosRef[1] + _v0[1];
    _rcsRoot[2] = structOriginRef[2] - cameraPosRef[2] + _v0[2];

    rotateQuatXYZInto(att, exX, exY, exZ, _v1);
    normalizeXYZInto(_v1[0], _v1[1], _v1[2], 0, 0, 1, _rcsDir);
    buildOrthonormalBasisInto(_rcsDir, _rcsU, _rcsV);

    const jitter = 0.92 + 0.12 * Math.sin(timeSec * 72 + jet.quad * 1.9 + i * 0.6);
    const len = ((isCmSolo ? 1.1 : 1.6) + (isCmSolo ? 1.8 : 2.6) * intensity) * jitter;
    _rcsTip[0] = _rcsRoot[0] + _rcsDir[0] * len;
    _rcsTip[1] = _rcsRoot[1] + _rcsDir[1] * len;
    _rcsTip[2] = _rcsRoot[2] + _rcsDir[2] * len;

    lerpRgbaInto(
      PALETTE.smRcsPlumeCore,
      PALETTE.smRcsPlumeCore,
      0,
      clamp(intensity * 1.1, 0.3, 1.0),
      _colScratch
    );
    plumeBatch.pushSegment(_rcsRoot, _rcsTip, _colScratch, isCmSolo ? 1.8 : 2.1, 0.95 * intensity);

    _rcsMid[0] = _rcsRoot[0] + _rcsDir[0] * (len * 0.66);
    _rcsMid[1] = _rcsRoot[1] + _rcsDir[1] * (len * 0.66);
    _rcsMid[2] = _rcsRoot[2] + _rcsDir[2] * (len * 0.66);
    const coneR = (isCmSolo ? 0.2 : 0.28) * (0.65 + 0.45 * intensity);
    lerpRgbaInto(
      PALETTE.smRcsPlumeOuter,
      PALETTE.smRcsPlumeOuter,
      0,
      clamp(intensity * 0.88, 0.22, 0.92),
      _colScratch2
    );

    for (let s = 0; s < 4; s++) {
      const ca = s === 0 ? coneR : s === 1 ? -coneR : 0;
      const sa = s === 2 ? coneR : s === 3 ? -coneR : 0;
      _v2[0] = _rcsMid[0] + _rcsU[0] * ca + _rcsV[0] * sa;
      _v2[1] = _rcsMid[1] + _rcsU[1] * ca + _rcsV[1] * sa;
      _v2[2] = _rcsMid[2] + _rcsU[2] * ca + _rcsV[2] * sa;
      plumeBatch.pushSegment(_rcsRoot, _v2, _colScratch2, 1.1, 0.78 * intensity);
    }
    pushCircleZeroAlloc(
      plumeBatch,
      _rcsMid,
      _rcsU,
      _rcsV,
      coneR,
      8,
      _colScratch2,
      1.0,
      0.68 * intensity
    );
  }
}

// Re-export helpers for convenience
export { vec3Add, vec3Scale };
