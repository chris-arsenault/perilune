/**
 * Procedural super-HD "Chimera" wireframe CAD geometry, watertight Pass 1
 * matte-void depth occluders, gimbaled AJ10-137 SPS & J-2 engine bells,
 * closed/open 4-petal S-IVB/SLA adapter assemblies, and cislunar vacuum plumes
 * for Apollo 11 CSM-107 "Columbia" & S-IVB-506.
 *
 * Frame: Right-handed Cislunar Body frame (strict SI meters, matching
 * `physics/cislunarPhysics.ts`):
 *   +Z = Longitudinal forward nose / main thrust axis (both J-2 & SPS accelerate +Z)
 *   +X = Dorsal / crew rendezvous window side
 *   +Y = Port / pitch axis
 *
 * Axial station conventions:
 * - CSM-local frame (`CSM_FREE_TDE`, `CSM_LM_DOCKED`):
 *     z = -2.38 m : AJ10-137 SPS nozzle exit plane (gimbal pivot at z = +1.50 m)
 *     z =  1.50 m : SM aft heatshield bulkhead (4.65 m SM length -> z = 6.15 m)
 *     z =  4.10 m : 4x SM RCS thruster quads (radius 1.98 m, matches physics!)
 *     z =  6.15 m : CM aft heatshield & SM/CM fairing ring (3.23 m CM -> z = 9.38 m)
 *     z =  9.68 m : CM forward docking collar (LM-5 Eagle mates nose-to-nose here)
 *     z = 10.18 m : Docking probe tip
 * - S-IVB + IU + SLA local frame (`SIVB_STACK`):
 *     z = -3.00 m : J-2 nozzle exit plane (gimbal pivot at z = 0.00 m)
 *     z =  0.20 m : S-IVB aft skirt -> z = 19.00 m tank top (6.60 m dia)
 *     z = 19.00 m : Instrument Unit avionics ring -> z = 19.90 m
 *     z = 19.90 m : SLA tapered shroud (6.60 m -> 3.91 m) -> z = 28.50 m (flush with SM base!)
 *
 * Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

import type { CompanionBodyState, ObservatorySnapshot, Vec3 } from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import {
  bodyPointToCamRel,
  clamp,
  quatRotateVec3,
  vec3Add,
  vec3Cross,
  vec3Normalize,
  vec3Scale,
  type Vec3Mut,
} from "../math";
import { PALETTE, withAlpha, type Rgba } from "../palette";
import {
  LM_GEOMETRY_CONSTANTS,
  buildLmWireframe,
  computeGimbaledExhaustDirBody,
  computeGimbaledNozzleExitBodyM,
  createDefaultLmGeometryState,
  type LmGeometryState,
  pushLmRcsPlumes,
} from "./lmGeometry";
import { addSolidBox, addSolidFrustum, applyGimbalRotation, pushWireFrustumZ } from "./primitives";

/** Authentic Apollo 11 CSM-107 Columbia & S-IVB-506 structural dimensions (meters). */
export const CSM_GEOMETRY_CONSTANTS = {
  /** Axial shift of CSM origin when mounted atop S-IVB+SLA in `SIVB_STACK` (m). */
  sivbStackCsmZOffsetM: 27.0,
  /** Service Module outer cylinder radius (m; authentic 3.91 m diameter). */
  smRadiusM: 1.955,
  /** Service Module aft bulkhead Z in CSM-local frame (m). */
  smBaseZM: 1.5,
  /** Service Module forward bulkhead / CM separation plane Z (m; 4.65 m SM length). */
  smTopZM: 6.15,
  /** Command Module base radius (m; 3.91 m diameter). */
  cmBaseRadiusM: 1.955,
  /** Command Module upper apex radius (m). */
  cmTopRadiusM: 0.52,
  /** Command Module upper pressure hull Z (m; 3.23 m CM height). */
  cmTopZM: 9.38,
  /** Forward docking collar Z where LM-5 Eagle mates nose-to-nose (m). */
  cmDockingCollarZM: 9.68,
  /** Forward docking probe tip Z (m). */
  cmDockingProbeTipZM: 10.18,
  /** Commander rendezvous window eye position in CSM-local frame looking +Z (m). */
  cmRendezvousEyeBodyM: [0.68, 0.34, 8.38] as Vec3,
  /** AJ10-137 SPS gimbal pivot Z (m, at SM aft bulkhead). */
  spsGimbalPivotZM: 1.5,
  /** AJ10-137 SPS nozzle length from pivot to exit plane (m; authentic 3.88 m). */
  spsNozzleLengthM: 3.88,
  /** AJ10-137 SPS throat radius (m). */
  spsThroatRadiusM: 0.28,
  /** AJ10-137 SPS vacuum nozzle exit radius (m; authentic 2.50 m exit diameter). */
  spsExitRadiusM: 1.25,
  /** SM RCS quad mounting radius (m; matches `physics/cislunarPhysics.ts`). */
  smRcsQuadRadiusM: 1.98,
  /** SM RCS quad Z station in CSM-local frame (m; matches `physics/cislunarPhysics.ts`). */
  smRcsQuadZM: 4.1,
  /** S-IVB main tank cylinder radius (m; authentic 6.60 m diameter). */
  s4bRadiusM: 3.3,
  /** S-IVB J-2 gimbal pivot Z in S-IVB local frame (m). */
  s4bJ2PivotZM: 0.0,
  /** S-IVB J-2 nozzle length from pivot to exit plane (m). */
  s4bJ2LengthM: 3.0,
  /** S-IVB J-2 throat radius (m). */
  s4bJ2ThroatRadiusM: 0.28,
  /** S-IVB J-2 vacuum nozzle exit radius (m; 2.05 m exit diameter). */
  s4bJ2ExitRadiusM: 1.025,
  /** S-IVB aft skirt base Z (m). */
  s4bAftSkirtZM: 0.2,
  /** S-IVB main tank top Z (m). */
  s4bTankTopZM: 19.0,
  /** Instrument Unit (IU) top Z (m; 0.9 m avionics ring). */
  iuTopZM: 19.9,
  /** SLA fairing top Z (m; 8.6 m tapered shroud 6.60 m -> 3.91 m, flush with SM base at 27.0 + 1.5 = 28.5 m). */
  slaTopZM: 28.5,
  /**
   * Axial shift center Z for detached `s4b-spent` open-SLA companion (m).
   * Places open SLA bay floor (`iuTopZM - s4bCenterZM = +4.00 m`) cleanly beneath
   * stowed `lm-eagle-stowed` Descent Stage bottom (`+4.72 m` in `s4b-spent` local frame).
   */
  s4bCenterZM: 15.9,
  /** Docked LM-5 Eagle origin offset in CSM-local frame so LM docking hatch mates flush at z = 9.68 m. */
  lmDockedOriginBodyM: [-0.18, 0.0, 12.9] as Vec3,
  /**
   * Axial Z station of stowed folded-gear LM-5 Eagle body origin inside the closed
   * S-IVB SLA shroud (`z = 19.9..28.5 m`, upright `+Z` docking hatch facing CSM nose).
   */
  sivbSlaLmMountZM: 19.9 + LM_GEOMETRY_CONSTANTS.slaMountOffsetAboveBaseM,
} as const;

/** Resolved cislunar LM separation, primary-focus, and landing-gear deployment state. */
export interface CislunarLmSeparationInfo {
  /** True during `LM_UNDOCKING` / `DOI_BURN` or once `mission.propellants.lmUndocked` is set. */
  readonly isUndockedOrDoi: boolean;
  /** True when primary `snapshot.vehicle` represents LM-5 Eagle (with CSM-107 as companion). */
  readonly primaryIsLm: boolean;
  /** True when camera should focus on LM-5 Eagle (`DOI_BURN` or `primaryIsLm`). */
  readonly focusOnLm: boolean;
  /** Effective LM-5 landing gear deployment fraction in `[0, 1]`. */
  readonly lmGearDeployFrac: number;
  /**
   * Synthetic axial separation distance beyond the docked collar along CSM `+Z` (m)
   * used when undocking/DOI is active without a separate LM companion body.
   */
  readonly syntheticSepM: number;
}

/** Mutable variant of `CislunarLmSeparationInfo` for zero-allocation per-frame reuse. */
export interface MutableCislunarLmSeparationInfo {
  isUndockedOrDoi: boolean;
  primaryIsLm: boolean;
  focusOnLm: boolean;
  lmGearDeployFrac: number;
  syntheticSepM: number;
}

/**
 * Zero-allocation case-insensitive ASCII check for whether `id` contains `"csm"`.
 */
function idContainsCsmIgnoreCase(id: string): boolean {
  const n = id.length;
  for (let i = 0; i <= n - 3; i++) {
    const c0 = id.charCodeAt(i) | 32;
    if (c0 === 99 && (id.charCodeAt(i + 1) | 32) === 115 && (id.charCodeAt(i + 2) | 32) === 109) {
      return true;
    }
  }
  return false;
}

/** Zero-allocation classifier identifying a `CSM_COLUMBIA` companion body. */
export function isCsmCompanion(comp: Pick<CompanionBodyState, "id" | "vehicleModel">): boolean {
  return comp.vehicleModel === "CSM_COLUMBIA" || idContainsCsmIgnoreCase(comp.id);
}

/** Zero-allocation classifier identifying an `LM-5 Eagle` companion body. */
export function isLmCompanion(comp: Pick<CompanionBodyState, "id" | "vehicleModel">): boolean {
  return (
    comp.vehicleModel === "LM_EAGLE_DESCENT" ||
    comp.vehicleModel === "LM_EAGLE_ASCENT" ||
    comp.id === "lm-eagle-stowed"
  );
}

/**
 * Populate `out` with the active cislunar LM separation, camera-focus, and landing gear
 * state (zero heap allocations).
 */
export function resolveCislunarLmStateInto(
  snapshot: ObservatorySnapshot | null,
  out: MutableCislunarLmSeparationInfo
): MutableCislunarLmSeparationInfo {
  if (!snapshot) {
    out.isUndockedOrDoi = false;
    out.primaryIsLm = false;
    out.focusOnLm = false;
    out.lmGearDeployFrac = 0;
    out.syntheticSepM = 0;
    return out;
  }

  const phase = snapshot.phase;
  const missionProp = snapshot.mission?.propellants;
  const isUndocking = phase === "LM_UNDOCKING";
  const isDoi = phase === "DOI_BURN";
  const isUndocked = isUndocking || isDoi || missionProp?.lmUndocked === true;

  let hasCsmCompanion = false;
  let hasLmCompanion = false;
  const comps = snapshot.companionBodies;
  if (comps && comps.length > 0) {
    for (let i = 0; i < comps.length; i++) {
      const c = comps[i];
      if (c.docked) {
        continue;
      }
      if (isCsmCompanion(c)) {
        hasCsmCompanion = true;
      } else if (isLmCompanion(c)) {
        hasLmCompanion = true;
      }
    }
  }

  const primaryIsLm =
    snapshot.stage.activeVehicle === "LM_EAGLE_DESCENT" ||
    snapshot.stage.activeVehicle === "LM_EAGLE_ASCENT" ||
    (isUndocked && hasCsmCompanion);
  const focusOnLm = primaryIsLm || isDoi;
  const defaultGearFrac = isDoi ? 1 : isUndocking ? 0.5 : isUndocked ? 1 : 0;
  const lmGearDeployFrac = clamp(missionProp?.lmGearDeployFrac ?? defaultGearFrac, 0, 1);
  const syntheticSepM =
    !primaryIsLm && isUndocked && !hasLmCompanion
      ? isDoi
        ? 24.0
        : 2.0 + 18.0 * lmGearDeployFrac
      : 0;

  out.isUndockedOrDoi = isUndocked;
  out.primaryIsLm = primaryIsLm;
  out.focusOnLm = focusOnLm;
  out.lmGearDeployFrac = lmGearDeployFrac;
  out.syntheticSepM = syntheticSepM;
  return out;
}

/** Pure convenience wrapper returning a `CislunarLmSeparationInfo` snapshot. */
export function resolveCislunarLmState(
  snapshot: ObservatorySnapshot | null
): CislunarLmSeparationInfo {
  return resolveCislunarLmStateInto(snapshot, {
    isUndockedOrDoi: false,
    primaryIsLm: false,
    focusOnLm: false,
    lmGearDeployFrac: 0,
    syntheticSepM: 0,
  });
}

const SIVB_STOWED_LM_TEMPLATE: LmGeometryState = createDefaultLmGeometryState();
const SIVB_STOWED_LM_SCRATCH = {
  dps: SIVB_STOWED_LM_TEMPLATE.dps,
  propellant: SIVB_STOWED_LM_TEMPLATE.propellant,
  legs: SIVB_STOWED_LM_TEMPLATE.legs,
  radarAntennaPosition: SIVB_STOWED_LM_TEMPLATE.radarAntennaPosition,
  showContactProbes: false,
  gearDeployFrac: 0,
};
const SIVB_STOWED_LM_ORIGIN: Vec3Mut = [0, 0, 0];
const SIVB_STOWED_LM_TRANSFORM = {
  centerWorldM: SIVB_STOWED_LM_ORIGIN,
  colorTint: PALETTE.lmStowedCyan,
  colorMix: 0.48,
  widthScale: 0.88,
  glowBoost: 0.14,
};
const PLUME_LM_STATE_SCRATCH: MutableCislunarLmSeparationInfo = {
  isUndockedOrDoi: false,
  primaryIsLm: false,
  focusOnLm: false,
  lmGearDeployFrac: 0,
  syntheticSepM: 0,
};

/**
 * Append the real folded-gear LM-5 Eagle wireframe mounted upright inside the closed
 * S-IVB SLA shroud (`z = 19.9..28.5 m`) in subtle cyan/gold X-ray accent styling.
 */
export function buildSivbStowedLmWireframe(
  batch: LineSegmentBatch,
  gearDeployFrac = 0,
  zShiftM = 0
): void {
  SIVB_STOWED_LM_SCRATCH.gearDeployFrac = clamp(gearDeployFrac, 0, 1);
  SIVB_STOWED_LM_ORIGIN[0] = 0;
  SIVB_STOWED_LM_ORIGIN[1] = 0;
  SIVB_STOWED_LM_ORIGIN[2] = CSM_GEOMETRY_CONSTANTS.sivbSlaLmMountZM + zShiftM;
  buildLmWireframe(batch, SIVB_STOWED_LM_SCRATCH, SIVB_STOWED_LM_TRANSFORM);
}

/** Static wireframe + solid depth-occluder pair for CSM-107 or S-IVB/SLA assemblies. */
export interface CsmAssemblyGeometry {
  readonly wireframe: LineSegmentBatch;
  readonly occluder: SolidMeshData;
}

/** Options controlling CSM-107 static geometry generation. */
export interface CsmStaticGeometryOptions {
  /** Axial Z shift applied to all vertices (m; default `0`). */
  readonly zOffsetM?: number;
  /** Whether the aft SM 4-dish High-Gain S-band antenna boom is deployed (default `true`). */
  readonly highGainDeployed?: boolean;
}

/** Options controlling S-IVB + IU + SLA geometry generation. */
export interface S4bSlaGeometryOptions {
  /** True for 4 open hinged SLA petals (`CSM_FREE_TDE` / `s4b-spent`), false for closed shroud (`SIVB_STACK`). */
  readonly slaPanelsDeployed: boolean;
  /** Axial Z shift applied to all vertices (e.g. `-s4bCenterZM` for centered detached companion; default `0`). */
  readonly zShiftM?: number;
  /** Include a static cold J-2 bell in the batch (default `true`; set `false` when driving J-2 bell dynamically). */
  readonly includeStaticJ2Bell?: boolean;
}

/** Compute a point on the Command Module conical outer skin at axial fraction `t in [0, 1]`. */
function cmSkinPoint(t: number, angleRad: number, zOffsetM: number, radialInset = 0): Vec3 {
  const c = CSM_GEOMETRY_CONSTANTS;
  const r = c.cmBaseRadiusM + (c.cmTopRadiusM - c.cmBaseRadiusM) * t + radialInset;
  const z = c.cmTopZM * t + c.smTopZM * (1 - t) + zOffsetM;
  return [Math.cos(angleRad) * r, Math.sin(angleRad) * r, z];
}

/**
 * Push a curved panel outline on a cylinder of radius `r` spanning `[ang0, ang1]` and `[z0, z1]`.
 */
function pushCylPanelGrid(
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

  // Horizontal radiator louver ribs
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
 * Build the super-HD Chimera wireframe + watertight solid depth occluder for
 * Apollo 11 **CSM-107 "Columbia"** (Command Module + Service Module + 6 bay
 * radiator grids + 4x SM RCS thruster quads + High-Gain 4-dish S-band antenna).
 *
 * The gimbaled AJ10-137 SPS engine bell is rendered separately via
 * `buildSpsBellDynamicGeometry` so it articulates live with TVC commands.
 */
export function buildCsmStaticGeometry(
  options: CsmStaticGeometryOptions = {}
): CsmAssemblyGeometry {
  const zOff = options.zOffsetM ?? 0;
  const hgaDeployed = options.highGainDeployed ?? true;
  const c = CSM_GEOMETRY_CONSTANTS;
  const z = (val: number): number => val + zOff;

  const batch = new LineSegmentBatch(2048);

  // =========================================================================
  // 1. SERVICE MODULE (SM) CYLINDER (3.91 m diameter x 4.65 m length)
  // =========================================================================
  pushWireFrustumZ(batch, {
    zBottom: z(c.smBaseZM),
    zTop: z(c.smTopZM),
    rBottom: c.smRadiusM,
    rTop: c.smRadiusM,
    ringSegments: 28,
    ribCount: 12,
    hoopFracs: [0, 0.12, 0.36, 0.62, 0.86, 1.0],
    ringColor: PALETTE.csmHullPrimary,
    ribColor: PALETTE.csmHullSecondary,
    ringWidthPx: 1.55,
    ribWidthPx: 1.15,
  });

  // SM aft heatshield bulkhead radial struts & SPS mounting ring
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

  // 6 SM equipment bay radiator panel grids (4 EPS bays + 2 ECS bays)
  const radR = c.smRadiusM + 0.012;
  const bayAnglesDeg: readonly [number, number, number, number][] = [
    // [startDeg, endDeg, zMin, zMax]
    [14, 72, 1.95, 5.55], // EPS Bay 1
    [108, 166, 1.95, 5.55], // EPS Bay 2
    [194, 252, 1.95, 5.55], // EPS Bay 3
    [288, 346, 1.95, 5.55], // EPS Bay 4
    [76, 104, 1.9, 3.45], // ECS Radiator Port
    [256, 284, 1.9, 3.45], // ECS Radiator Starboard
  ];
  for (const [deg0, deg1, bz0, bz1] of bayAnglesDeg) {
    const a0 = (deg0 * Math.PI) / 180;
    const a1 = (deg1 * Math.PI) / 180;
    const isEcs = deg1 - deg0 < 40;
    pushCylPanelGrid(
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

  // 4x SM RCS Thruster Quad Pods at 90 deg intervals (+X, +Y, -X, -Y at z = 4.10 m)
  const quadAngles = [0, Math.PI * 0.5, Math.PI, Math.PI * 1.5];
  const qZ = z(c.smRcsQuadZM);
  for (let q = 0; q < 4; q++) {
    const ang = quadAngles[q];
    const ca = Math.cos(ang);
    const sa = Math.sin(ang);
    const tx = -sa;
    const ty = ca;

    // Aerodynamic RCS quad housing blister on SM skin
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

    // 4 Marquardt R-4D vernier nozzle bells: +Z (fore), -Z (aft), +tangential (left), -tangential (right)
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
      batch.pushCircle(tip, u, v, 0.09, 8, PALETTE.csmDockingCyan, 1.0, 0.25);
    }
  }

  // High-Gain 4-Dish S-Band Antenna Boom (deployed on aft -X/-Y quadrant)
  if (hgaDeployed) {
    const boomRoot: Vec3 = [-1.45, -1.28, z(1.78)];
    const boomKnee: Vec3 = [-2.55, -1.78, z(1.12)];
    const clusterHub: Vec3 = [-3.08, -2.02, z(0.58)];
    batch.pushSegment(boomRoot, boomKnee, PALETTE.csmHullSecondary, 1.45, 0);
    batch.pushSegment(boomKnee, clusterHub, PALETTE.csmHighGainGold, 1.45, 0.2);
    // Support truss brace from aft SM bulkhead
    batch.pushSegment([-1.65, -0.95, z(1.52)], boomKnee, PALETTE.csmHullDetail, 1.0, 0);

    // 4-dish parabolic cloverleaf cluster facing aft/Earthward
    const dishNormal = vec3Normalize([-0.55, -0.35, -0.76]);
    const dishU = vec3Normalize(vec3Cross(dishNormal, [0, 0, 1]));
    const dishV = vec3Cross(dishNormal, dishU);
    const dishOff = 0.44;
    const dishR = 0.36;
    const dishDirs: readonly [number, number][] = [
      [1, 1],
      [-1, 1],
      [-1, -1],
      [1, -1],
    ];
    for (const [su, sv] of dishDirs) {
      const dCenter: Vec3 = [
        clusterHub[0] + (dishU[0] * su + dishV[0] * sv) * (dishOff * 0.72),
        clusterHub[1] + (dishU[1] * su + dishV[1] * sv) * (dishOff * 0.72),
        clusterHub[2] + (dishU[2] * su + dishV[2] * sv) * (dishOff * 0.72),
      ];
      batch.pushSegment(clusterHub, dCenter, PALETTE.csmHullSecondary, 1.0, 0);
      batch.pushCircle(dCenter, dishU, dishV, dishR, 14, PALETTE.csmHighGainGold, 1.35, 0.32);
      batch.pushCircle(
        vec3Add(dCenter, vec3Scale(dishNormal, 0.08)),
        dishU,
        dishV,
        dishR * 0.45,
        10,
        PALETTE.csmHullSecondary,
        0.9,
        0.15
      );
    }
    // Central tracking acquisition horn
    const hornTip = vec3Add(clusterHub, vec3Scale(dishNormal, 0.48));
    batch.pushSegment(clusterHub, hornTip, PALETTE.csmDockingCyan, 1.25, 0.4);
  }

  // =========================================================================
  // 2. COMMAND MODULE (CM) CONICAL FRUSTUM (3.91 m base -> 1.04 m apex, 3.23 m tall)
  // =========================================================================
  // SM-to-CM fairing ring & ablative heatshield aft torus
  const cmBaseZ = z(c.smTopZM);
  batch.pushCircle(
    [0, 0, cmBaseZ - 0.08],
    [1, 0, 0],
    [0, 1, 0],
    c.cmBaseRadiusM + 0.04,
    28,
    PALETTE.csmHeatshieldAmber,
    1.75,
    0.25
  );
  batch.pushCircle(
    [0, 0, cmBaseZ + 0.12],
    [1, 0, 0],
    [0, 1, 0],
    c.cmBaseRadiusM + 0.02,
    28,
    PALETTE.csmHeatshieldAmber,
    1.35,
    0.15
  );
  // 6 radial SM/CM separation tension tie straps
  for (let i = 0; i < 6; i++) {
    const a = (i / 6) * Math.PI * 2 + Math.PI / 6;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const r = c.cmBaseRadiusM + 0.05;
    batch.pushSegment(
      [ca * r, sa * r, cmBaseZ - 0.28],
      [ca * r, sa * r, cmBaseZ + 0.24],
      PALETTE.csmHullPrimary,
      1.35,
      0
    );
  }

  // CM conical pressure hull (12 meridians + 5 station hoops)
  pushWireFrustumZ(batch, {
    zBottom: cmBaseZ,
    zTop: z(c.cmTopZM),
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

  // SM-to-CM umbilical fairing blister (+X/-Y side spanning z = 5.45..6.82 m)
  const umbAng = -0.52;
  const umbC = Math.cos(umbAng);
  const umbS = Math.sin(umbAng);
  const umbTx = -umbS;
  const umbTy = umbC;
  const umbBot: Vec3[] = [
    [umbC * 2.02 - umbTx * 0.2, umbS * 2.02 - umbTy * 0.2, z(5.45)],
    [umbC * 2.02 + umbTx * 0.2, umbS * 2.02 + umbTy * 0.2, z(5.45)],
    [umbC * 2.18 + umbTx * 0.14, umbS * 2.18 + umbTy * 0.14, z(6.15)],
    [umbC * 2.18 - umbTx * 0.14, umbS * 2.18 - umbTy * 0.14, z(6.15)],
  ];
  const umbTop: Vec3[] = [
    [umbC * 1.82 - umbTx * 0.14, umbS * 1.82 - umbTy * 0.14, z(6.78)],
    [umbC * 1.82 + umbTx * 0.14, umbS * 1.82 + umbTy * 0.14, z(6.78)],
  ];
  batch.pushPolyline(umbBot, PALETTE.csmHeatshieldAmber, 1.3, 0.2, true);
  batch.pushSegment(umbBot[2], umbTop[1], PALETTE.csmHeatshieldAmber, 1.25, 0.2);
  batch.pushSegment(umbBot[3], umbTop[0], PALETTE.csmHeatshieldAmber, 1.25, 0.2);
  batch.pushSegment(umbTop[0], umbTop[1], PALETTE.csmHeatshieldAmber, 1.25, 0.2);

  // Crew forward rendezvous windows (+X slope at +/-22 deg, t in [0.54, 0.78])
  for (const sign of [1, -1] as const) {
    const aCenter = sign * 0.38;
    const da = 0.16;
    const winPts: Vec3[] = [
      cmSkinPoint(0.54, aCenter - da, zOff, 0.02),
      cmSkinPoint(0.54, aCenter + da, zOff, 0.02),
      cmSkinPoint(0.78, aCenter + da * 0.85, zOff, 0.02),
      cmSkinPoint(0.78, aCenter - da * 0.85, zOff, 0.02),
    ];
    batch.pushPolyline(winPts, PALETTE.csmDockingCyan, 1.55, 0.45, true);
  }

  // Crew side observation windows (+/-88 deg, t in [0.34, 0.56])
  for (const sign of [1, -1] as const) {
    const aCenter = sign * 1.54;
    const da = 0.14;
    const sideWin: Vec3[] = [
      cmSkinPoint(0.34, aCenter - da, zOff, 0.02),
      cmSkinPoint(0.34, aCenter + da, zOff, 0.02),
      cmSkinPoint(0.56, aCenter + da, zOff, 0.02),
      cmSkinPoint(0.56, aCenter - da, zOff, 0.02),
    ];
    batch.pushPolyline(sideWin, PALETTE.lmWindowFrame, 1.35, 0.2, true);
  }

  // Unified Crew Hatch outline on +X dorsal face (t in [0.18, 0.46])
  const hatchPts: Vec3[] = [
    cmSkinPoint(0.18, -0.24, zOff, 0.02),
    cmSkinPoint(0.18, 0.24, zOff, 0.02),
    cmSkinPoint(0.46, 0.24, zOff, 0.02),
    cmSkinPoint(0.46, -0.24, zOff, 0.02),
  ];
  batch.pushPolyline(hatchPts, PALETTE.csmHullPrimary, 1.35, 0, true);

  // CM aft reaction control thruster markings (reentry RCS ports near heatshield rim)
  const cmRcsAngles = [0.65, 2.49, 3.79, 5.63, Math.PI, 0];
  for (const a of cmRcsAngles) {
    const center = cmSkinPoint(0.12, a, zOff, 0.03);
    const n = vec3Normalize([Math.cos(a), Math.sin(a), 0.45]);
    const u = vec3Normalize(vec3Cross(n, [0, 0, 1]));
    const v = vec3Cross(n, u);
    batch.pushCircle(center, u, v, 0.085, 6, PALETTE.csmHeatshieldAmber, 1.15, 0.25);
  }

  // =========================================================================
  // 3. FORWARD DOCKING TUNNEL & PROBE ASSEMBLY (+Z APEX)
  // =========================================================================
  pushWireFrustumZ(batch, {
    zBottom: z(c.cmTopZM),
    zTop: z(c.cmDockingCollarZM),
    rBottom: 0.5,
    rTop: 0.46,
    ringSegments: 18,
    ribCount: 6,
    hoopFracs: [0, 0.5, 1.0],
    ringColor: PALETTE.csmHullPrimary,
    ribColor: PALETTE.csmDockingCyan,
    ringWidthPx: 1.5,
    ribWidthPx: 1.1,
    glowWeight: 0.25,
  });

  // Apollo docking capture probe & 3 tripod capture legs extending to z = 10.18 m
  const collarZ = z(c.cmDockingCollarZM);
  const probeTipZ = z(c.cmDockingProbeTipZM);
  batch.pushSegment([0, 0, collarZ - 0.1], [0, 0, probeTipZ], PALETTE.csmDockingCyan, 1.7, 0.55);
  batch.pushCircle(
    [0, 0, probeTipZ],
    [1, 0, 0],
    [0, 1, 0],
    0.11,
    10,
    PALETTE.csmDockingCyan,
    1.5,
    0.7
  );
  for (let i = 0; i < 3; i++) {
    const a = (i / 3) * Math.PI * 2;
    batch.pushSegment(
      [Math.cos(a) * 0.42, Math.sin(a) * 0.42, collarZ],
      [Math.cos(a) * 0.08, Math.sin(a) * 0.08, probeTipZ - 0.1],
      PALETTE.csmHullSecondary,
      1.1,
      0.15
    );
  }

  // =========================================================================
  // 4. WATERTIGHT SOLID DEPTH OCCLUDER (PASS 1 MATTE-VOID HIDDEN-LINE MASK)
  // =========================================================================
  const occ = new SolidMeshBuilder();
  const inset = 0.03;
  // Service Module cylinder
  addSolidFrustum(
    occ,
    z(c.smBaseZM + inset),
    z(c.smTopZM),
    c.smRadiusM - inset,
    c.smRadiusM - inset,
    20
  );
  // Command Module conical pressure hull
  addSolidFrustum(
    occ,
    z(c.smTopZM),
    z(c.cmTopZM),
    c.cmBaseRadiusM - inset,
    c.cmTopRadiusM - inset,
    20
  );
  // Forward docking tunnel collar
  addSolidFrustum(occ, z(c.cmTopZM), z(c.cmDockingCollarZM - 0.02), 0.47, 0.43, 14);

  return {
    wireframe: batch,
    occluder: occ.build(),
  };
}

/**
 * Push the live gimbaled **AJ10-137 SPS vacuum engine bell** (2.50 m exit diameter x
 * 3.88 m length) into `batch`, pivoting smoothly about `spsGimbalPivotZM` via
 * `applyGimbalRotation(localPt, gimbalPitchRad, gimbalYawRad)`.
 */
export function buildSpsBellDynamicGeometry(
  batch: LineSegmentBatch,
  gimbalPitchRad: number,
  gimbalYawRad: number,
  ignited: boolean,
  zOffsetM = 0
): void {
  const c = CSM_GEOMETRY_CONSTANTS;
  const pivotZ = c.spsGimbalPivotZM + zOffsetM;
  const len = c.spsNozzleLengthM;
  const rThroat = c.spsThroatRadiusM;
  const rExit = c.spsExitRadiusM;

  const ringColor = ignited ? PALETTE.csmSpsHot : PALETTE.csmSpsCold;
  const ribColor = ignited ? withAlpha(PALETTE.spsPlumeInner, 0.92) : PALETTE.csmHullSecondary;
  const glow = ignited ? 0.78 : 0.08;

  // Parabolic vacuum bell profile fractions (0 = throat at pivot, 1 = exit plane)
  const fracs = [0.0, 0.14, 0.32, 0.54, 0.78, 1.0];
  const segs = 22;
  const ribs = 12;
  const rings: Vec3[][] = [];

  for (let rIdx = 0; rIdx < fracs.length; rIdx++) {
    const f = fracs[rIdx];
    // Parabolic columbium nozzle contour expanding rapidly near throat
    const r = rThroat + (rExit - rThroat) * Math.pow(f, 0.62);
    const localZ = -f * len;
    const pts: Vec3[] = [];
    for (let s = 0; s < segs; s++) {
      const a = (s / segs) * Math.PI * 2;
      const rot = applyGimbalRotation(
        [Math.cos(a) * r, Math.sin(a) * r, localZ],
        gimbalPitchRad,
        gimbalYawRad
      );
      pts.push([rot[0], rot[1], pivotZ + rot[2]]);
    }
    const isRim = rIdx === fracs.length - 1 || rIdx === 0;
    batch.pushPolyline(pts, ringColor, isRim ? 1.85 : 1.25, rIdx >= 3 ? glow : glow * 0.55, true);
    rings.push(pts);
  }

  // Longitudinal nozzle stiffener ribs
  for (let k = 0; k < ribs; k++) {
    const sIdx = Math.round((k / ribs) * segs) % segs;
    for (let rIdx = 0; rIdx < fracs.length - 1; rIdx++) {
      batch.pushSegment(
        rings[rIdx][sIdx],
        rings[rIdx + 1][sIdx],
        ribColor,
        1.05,
        rIdx >= 2 ? glow * 0.7 : glow * 0.35
      );
    }
  }

  // 2 electromechanical TVC gimbal actuator struts connecting SM bulkhead to nozzle collar
  const collarAttachAngles = [0.35, 1.92];
  for (const a of collarAttachAngles) {
    const upperAnchor: Vec3 = [Math.cos(a) * 0.92, Math.sin(a) * 0.92, pivotZ];
    const rotAttach = applyGimbalRotation(
      [Math.cos(a) * 0.58, Math.sin(a) * 0.58, -0.72],
      gimbalPitchRad,
      gimbalYawRad
    );
    batch.pushSegment(
      upperAnchor,
      [rotAttach[0], rotAttach[1], pivotZ + rotAttach[2]],
      PALETTE.csmHullDetail,
      1.15,
      0
    );
  }
}

/**
 * Push the live gimbaled **S-IVB single vacuum J-2 engine bell** (2.05 m exit
 * diameter x 3.0 m length) pivoting about `s4bJ2PivotZM`.
 */
export function buildS4bJ2BellDynamicGeometry(
  batch: LineSegmentBatch,
  gimbalPitchRad: number,
  gimbalYawRad: number,
  ignited: boolean,
  zShiftM = 0
): void {
  const c = CSM_GEOMETRY_CONSTANTS;
  const pivotZ = c.s4bJ2PivotZM + zShiftM;
  const len = c.s4bJ2LengthM;
  const rThroat = c.s4bJ2ThroatRadiusM;
  const rExit = c.s4bJ2ExitRadiusM;

  const ringColor = ignited ? PALETTE.j2PlumeInner : PALETTE.svEngineCold;
  const ribColor = ignited ? PALETTE.j2PlumeCore : PALETTE.svHullSecondary;
  const glow = ignited ? 0.8 : 0.06;

  const fracs = [0.0, 0.18, 0.42, 0.7, 1.0];
  const segs = 20;
  const ribs = 10;
  const rings: Vec3[][] = [];

  for (let rIdx = 0; rIdx < fracs.length; rIdx++) {
    const f = fracs[rIdx];
    const r = rThroat + (rExit - rThroat) * Math.pow(f, 0.65);
    const localZ = -f * len;
    const pts: Vec3[] = [];
    for (let s = 0; s < segs; s++) {
      const a = (s / segs) * Math.PI * 2;
      const rot = applyGimbalRotation(
        [Math.cos(a) * r, Math.sin(a) * r, localZ],
        gimbalPitchRad,
        gimbalYawRad
      );
      pts.push([rot[0], rot[1], pivotZ + rot[2]]);
    }
    batch.pushPolyline(
      pts,
      ringColor,
      rIdx === fracs.length - 1 ? 1.8 : 1.2,
      rIdx >= 2 ? glow : glow * 0.5,
      true
    );
    rings.push(pts);
  }

  for (let k = 0; k < ribs; k++) {
    const sIdx = Math.round((k / ribs) * segs) % segs;
    for (let rIdx = 0; rIdx < fracs.length - 1; rIdx++) {
      batch.pushSegment(rings[rIdx][sIdx], rings[rIdx + 1][sIdx], ribColor, 1.0, glow * 0.65);
    }
  }
}

/**
 * Build the **S-IVB-506 + Instrument Unit + SLA** super-HD wireframe & solid
 * depth occluder in either:
 * - Closed shroud mode (`slaPanelsDeployed: false`) for `SIVB_STACK` TLI burn, OR
 * - Open 4-petal hinged SLA mode (`slaPanelsDeployed: true`) for `CSM_FREE_TDE` &
 *   detached `s4b-spent` companion!
 */
export function buildS4bSlaGeometry(options: S4bSlaGeometryOptions): CsmAssemblyGeometry {
  const zShift = options.zShiftM ?? 0;
  const includeStaticJ2 = options.includeStaticJ2Bell ?? true;
  const c = CSM_GEOMETRY_CONSTANTS;
  const z = (val: number): number => val + zShift;

  const batch = new LineSegmentBatch(2048);
  const occ = new SolidMeshBuilder();
  const inset = 0.04;

  // =========================================================================
  // 1. S-IVB AFT THRUST STRUCTURE & MAIN TANK CYLINDER (6.6 m dia x 17.8 m)
  // =========================================================================
  pushWireFrustumZ(batch, {
    zBottom: z(c.s4bAftSkirtZM),
    zTop: z(2.2),
    rBottom: c.s4bRadiusM,
    rTop: c.s4bRadiusM,
    ringSegments: 28,
    ribCount: 12,
    hoopFracs: [0, 0.5, 1.0],
    ringColor: PALETTE.svHullSecondary,
    ribColor: PALETTE.svHullDetail,
    ringWidthPx: 1.45,
    ribWidthPx: 1.05,
  });

  // Aft thrust cone connecting J-2 mount to S-IVB skirt
  pushWireFrustumZ(batch, {
    zBottom: z(c.s4bJ2PivotZM + 0.1),
    zTop: z(1.8),
    rBottom: 0.95,
    rTop: c.s4bRadiusM - 0.18,
    ringSegments: 16,
    ribCount: 8,
    hoopFracs: [0, 1.0],
    ringColor: PALETTE.svHullDetail,
    ringWidthPx: 1.1,
  });

  // 2x S-IVB Auxiliary Propulsion System (APS) ullage/attitude pods at +/-Y
  for (const sign of [1, -1] as const) {
    const py = sign * (c.s4bRadiusM + 0.22);
    const podPts: Vec3[] = [
      [-0.36, py, z(0.75)],
      [0.36, py, z(0.75)],
      [0.28, py, z(2.45)],
      [-0.28, py, z(2.45)],
    ];
    batch.pushPolyline(podPts, PALETTE.svUmbilicalTunnel, 1.35, 0.2, true);
    batch.pushSegment([0, sign * c.s4bRadiusM, z(1.6)], [0, py, z(1.6)], PALETTE.svHullDetail, 1.0);
  }

  // Main LH2/LOX tank cylinder (z = 2.2..17.6 m) with Apollo roll bands
  pushWireFrustumZ(batch, {
    zBottom: z(2.2),
    zTop: z(c.s4bTankTopZM),
    rBottom: c.s4bRadiusM,
    rTop: c.s4bRadiusM,
    ringSegments: 28,
    ribCount: 16,
    hoopFracs: [0, 0.18, 0.38, 0.58, 0.78, 1.0],
    ringColor: PALETTE.svHullPrimary,
    ribColor: PALETTE.svHullSecondary,
    ringWidthPx: 1.6,
    ribWidthPx: 1.15,
  });

  // Dark roll-pattern quadrant accent stripes & LH2 external feedline tunnel
  for (const ang of [Math.PI * 0.25, Math.PI * 1.25]) {
    const r = c.s4bRadiusM + 0.02;
    batch.pushSegment(
      [Math.cos(ang) * r, Math.sin(ang) * r, z(4.8)],
      [Math.cos(ang) * r, Math.sin(ang) * r, z(10.6)],
      PALETTE.svRollBandDark,
      2.0,
      0
    );
  }
  const feedR = c.s4bRadiusM + 0.12;
  batch.pushSegment(
    [feedR, -0.14, z(1.8)],
    [feedR, -0.14, z(17.4)],
    PALETTE.svUmbilicalTunnel,
    1.2
  );
  batch.pushSegment([feedR, 0.14, z(1.8)], [feedR, 0.14, z(17.4)], PALETTE.svUmbilicalTunnel, 1.2);

  // =========================================================================
  // 2. INSTRUMENT UNIT (IU) AVIONICS RING (z = 17.6..18.5 m)
  // =========================================================================
  pushWireFrustumZ(batch, {
    zBottom: z(c.s4bTankTopZM),
    zTop: z(c.iuTopZM),
    rBottom: c.s4bRadiusM,
    rTop: c.s4bRadiusM,
    ringSegments: 28,
    ribCount: 12,
    hoopFracs: [0, 0.5, 1.0],
    ringColor: PALETTE.svIuCyan,
    ribColor: PALETTE.svIuCyan,
    ringWidthPx: 1.65,
    ribWidthPx: 1.1,
    glowWeight: 0.45,
  });

  // Solid occluder for S-IVB + IU cylinder
  addSolidFrustum(
    occ,
    z(c.s4bAftSkirtZM + inset),
    z(c.iuTopZM),
    c.s4bRadiusM - inset,
    c.s4bRadiusM - inset,
    20
  );

  // =========================================================================
  // 3. SPACECRAFT-LM ADAPTER (SLA) — CLOSED SHROUD OR 4 OPEN HINGED PETALS
  // =========================================================================
  const slaBaseZ = c.iuTopZM;
  const slaLen = c.slaTopZM - slaBaseZ; // 8.5 m

  if (!options.slaPanelsDeployed) {
    // Closed tapered SLA shroud enclosing LM-5 Eagle & SPS bell
    pushWireFrustumZ(batch, {
      zBottom: z(slaBaseZ),
      zTop: z(c.slaTopZM),
      rBottom: c.s4bRadiusM,
      rTop: c.smRadiusM,
      ringSegments: 28,
      ribCount: 12,
      hoopFracs: [0, 0.25, 0.5, 0.75, 1.0],
      ringColor: PALETTE.svHullPrimary,
      ribColor: PALETTE.svHullSecondary,
      ringWidthPx: 1.55,
      ribWidthPx: 1.15,
    });
    // 4 SLA petal separation seams at 45 / 135 / 225 / 315 deg
    for (let p = 0; p < 4; p++) {
      const a = ((p * 90 + 45) * Math.PI) / 180;
      const ca = Math.cos(a);
      const sa = Math.sin(a);
      batch.pushSegment(
        [ca * (c.s4bRadiusM + 0.02), sa * (c.s4bRadiusM + 0.02), z(slaBaseZ)],
        [ca * (c.smRadiusM + 0.02), sa * (c.smRadiusM + 0.02), z(c.slaTopZM)],
        PALETTE.csmHeatshieldAmber,
        1.4,
        0.2
      );
    }
    // Watertight SLA solid occluder frustum
    addSolidFrustum(
      occ,
      z(slaBaseZ),
      z(c.slaTopZM - 0.04),
      c.s4bRadiusM - inset,
      c.smRadiusM - inset,
      20
    );
  } else {
    // 4 OPEN HINGED SLA PETAL PANELS (splayed outward 45 deg at IU hinge ring!)
    // Interior LM hold-down truss ring visible inside the open SLA bay
    batch.pushCircle(
      [0, 0, z(slaBaseZ + 0.12)],
      [1, 0, 0],
      [0, 1, 0],
      2.22,
      16,
      PALETTE.csmDockingCyan,
      1.3,
      0.3
    );
    for (let s = 0; s < 4; s++) {
      const a = (s * Math.PI) / 2;
      batch.pushSegment(
        [Math.cos(a) * 2.22, Math.sin(a) * 2.22, z(slaBaseZ + 0.12)],
        [Math.cos(a) * c.s4bRadiusM, Math.sin(a) * c.s4bRadiusM, z(slaBaseZ + 0.12)],
        PALETTE.svHullSecondary,
        1.2,
        0
      );
    }

    const hingeOpenRad = (45 * Math.PI) / 180;
    const sinH = Math.sin(hingeOpenRad);
    const cosH = Math.cos(hingeOpenRad);
    const petalArcSteps = 4;
    const petalRibFracs = [0, 0.35, 0.7, 1.0];

    for (let p = 0; p < 4; p++) {
      const aStart = (p * 90 - 43) * (Math.PI / 180);
      const aEnd = (p * 90 + 43) * (Math.PI / 180);
      const aMid = (p * 90 * Math.PI) / 180;
      const radDirX = Math.cos(aMid);
      const radDirY = Math.sin(aMid);

      // Transform a point on the closed SLA cone (angle, frac) by hinging outward about the
      // tangent line at (rBottom * radDir, z = slaBaseZ)
      const petalPt = (ang: number, f: number): Vec3 => {
        const rClosed = c.s4bRadiusM + (c.smRadiusM - c.s4bRadiusM) * f;
        const zClosed = f * slaLen;
        const x0 = Math.cos(ang) * rClosed;
        const y0 = Math.sin(ang) * rClosed;
        // Signed radial distance inward/outward relative to hinge point on radius s4bRadiusM
        const dr = x0 * radDirX + y0 * radDirY - c.s4bRadiusM;
        const tProjX = x0 - (dr + c.s4bRadiusM) * radDirX;
        const tProjY = y0 - (dr + c.s4bRadiusM) * radDirY;
        // Rotate (dr, zClosed) outward by hingeOpenRad
        const drOut = dr * cosH + zClosed * sinH;
        const zOut = -dr * sinH + zClosed * cosH;
        return [
          tProjX + (c.s4bRadiusM + drOut) * radDirX,
          tProjY + (c.s4bRadiusM + drOut) * radDirY,
          z(slaBaseZ + zOut),
        ];
      };

      // Curved hoop ribs along each petal
      for (let rf = 0; rf < petalRibFracs.length; rf++) {
        const f = petalRibFracs[rf];
        const arcPts: Vec3[] = [];
        for (let i = 0; i <= petalArcSteps; i++) {
          const ang = aStart + ((aEnd - aStart) * i) / petalArcSteps;
          arcPts.push(petalPt(ang, f));
        }
        const isEdge = rf === 0 || rf === petalRibFracs.length - 1;
        batch.pushPolyline(
          arcPts,
          isEdge ? PALETTE.svHullPrimary : PALETTE.svHullSecondary,
          isEdge ? 1.55 : 1.05,
          isEdge ? 0.15 : 0,
          false
        );
      }

      // Meridional edge & center stringers along each petal
      for (let i = 0; i <= petalArcSteps; i++) {
        const ang = aStart + ((aEnd - aStart) * i) / petalArcSteps;
        const isBorder = i === 0 || i === petalArcSteps;
        batch.pushSegment(
          petalPt(ang, 0),
          petalPt(ang, 1),
          isBorder ? PALETTE.csmHeatshieldAmber : PALETTE.svHullDetail,
          isBorder ? 1.5 : 0.95,
          isBorder ? 0.2 : 0
        );
      }

      // Curved multi-strip solid occluder tessellated across `petalArcSteps` x axial ribs so
      // the curved petal shell never cuts a flat chord across interior wireframe hoops/stringers!
      const stripFracs = [0.02, 0.35, 0.7, 0.98];
      const gridIdx: number[][] = [];
      for (let rf = 0; rf < stripFracs.length; rf++) {
        const f = stripFracs[rf];
        const row: number[] = [];
        for (let i = 0; i <= petalArcSteps; i++) {
          const ang = aStart + ((aEnd - aStart) * i) / petalArcSteps;
          const pt = petalPt(ang, f);
          row.push(occ.addVertex(pt[0], pt[1], pt[2]));
        }
        gridIdx.push(row);
      }
      for (let rf = 0; rf < stripFracs.length - 1; rf++) {
        for (let i = 0; i < petalArcSteps; i++) {
          occ.addQuad(
            gridIdx[rf][i],
            gridIdx[rf][i + 1],
            gridIdx[rf + 1][i + 1],
            gridIdx[rf + 1][i]
          );
        }
      }
    }
  }

  // Static cold J-2 bell (e.g. for detached `s4b-spent` companion)
  if (includeStaticJ2) {
    buildS4bJ2BellDynamicGeometry(batch, 0, 0, false, zShift);
  }

  // Tiny solid plug for aft thrust dome
  addSolidBox(occ, -0.7, 0.7, -0.7, 0.7, z(0.15), z(0.55));

  return {
    wireframe: batch,
    occluder: occ.build(),
  };
}

/**
 * Push a luminous vacuum expansion plume cone into `plumeBatch` in camera-relative coords.
 */
function pushVacuumBellPlume(
  plumeBatch: LineSegmentBatch,
  exitRel: Vec3,
  exhaustDirEci: Vec3,
  exitRadiusM: number,
  maxLenM: number,
  spreadSlope: number,
  coreColor: Rgba,
  innerColor: Rgba,
  outerColor: Rgba,
  timeSec: number,
  ribs: number
): void {
  const ref: Vec3 = Math.abs(exhaustDirEci[2]) < 0.85 ? [0, 0, 1] : [1, 0, 0];
  const u = vec3Normalize(vec3Cross(exhaustDirEci, ref));
  const v = vec3Cross(exhaustDirEci, u);

  const ringFracs = [0.06, 0.22, 0.44, 0.7, 1.0];
  const prevRing: Vec3Mut[] = [];

  for (let rIdx = 0; rIdx < ringFracs.length; rIdx++) {
    const f = ringFracs[rIdx];
    const dist = f * maxLenM;
    const center = vec3Add(exitRel, vec3Scale(exhaustDirEci, dist));
    const outerR = exitRadiusM * (1.0 + spreadSlope * Math.pow(f, 0.84));
    const alphaOuter = clamp(1 - f * 0.74, 0.14, 0.96);
    const col = rIdx <= 1 ? withAlpha(innerColor, alphaOuter) : withAlpha(outerColor, alphaOuter);
    const glow = clamp(1.0 - f * 0.42, 0.35, 1.0);

    plumeBatch.pushCircle(center, u, v, outerR, 18, col, 2.0 - f * 0.55, glow);

    // Incandescent vacuum shock core rings
    if (f <= 0.72) {
      const wave = 0.74 + 0.26 * Math.abs(Math.sin(f * Math.PI * 2.4 - timeSec * 14));
      const coreR = Math.max(0.14, exitRadiusM * (0.64 - 0.42 * f) * wave);
      plumeBatch.pushCircle(
        center,
        u,
        v,
        coreR,
        14,
        withAlpha(coreColor, clamp(1 - f * 0.82, 0.22, 1.0)),
        1.95,
        1.0
      );
    }

    const curRing: Vec3Mut[] = [];
    for (let k = 0; k < ribs; k++) {
      const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.38;
      const ca = Math.cos(ang) * outerR;
      const sa = Math.sin(ang) * outerR;
      curRing.push([
        center[0] + u[0] * ca + v[0] * sa,
        center[1] + u[1] * ca + v[1] * sa,
        center[2] + u[2] * ca + v[2] * sa,
      ]);
    }

    if (rIdx === 0) {
      for (let k = 0; k < ribs; k++) {
        const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.38;
        const ca = Math.cos(ang) * exitRadiusM;
        const sa = Math.sin(ang) * exitRadiusM;
        const rootPt: Vec3 = [
          exitRel[0] + u[0] * ca + v[0] * sa,
          exitRel[1] + u[1] * ca + v[1] * sa,
          exitRel[2] + u[2] * ca + v[2] * sa,
        ];
        plumeBatch.pushSegment(rootPt, curRing[k], col, 1.5, glow);
      }
    } else {
      for (let k = 0; k < ribs; k++) {
        plumeBatch.pushSegment(prevRing[k], curRing[k], col, 1.25, glow * 0.88);
      }
    }

    prevRing.length = 0;
    for (const pt of curRing) {
      prevRing.push(pt);
    }
  }

  // Central high-energy vacuum spine
  const coreTip = vec3Add(exitRel, vec3Scale(exhaustDirEci, maxLenM * 0.65));
  plumeBatch.pushSegment(exitRel, coreTip, coreColor, 2.5, 1.0);
}

/**
 * Push live cislunar propulsion plumes into `plumeBatch` using **vehicle-relative
 * Float64 coordinates** (vehicle CG at `[0, 0, 0]`, `cameraPosRelM` in vehicle-relative
 * meters) for zero float32 jitter even at 384,400 km:
 *   1. S-IVB J-2 TLI cryogenic blue-white/violet vacuum shock fan (`activeEngine === "J2_TLI"`)
 *   2. CSM AJ10-137 SPS warm gold-amber / crimson-rose vacuum bell (`activeEngine === "SPS"`)
 *   3. 16-jet SM RCS crisp ice-white vernier thruster cones (`vehicle.rcsJets`)
 */
export function pushCislunarPlumes(
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosRelM: Vec3,
  nowMs: number
): void {
  const { vehicle, cislunar } = snapshot;
  const att = vehicle.attitude;
  const timeSec = nowMs * 0.001;
  const c = CSM_GEOMETRY_CONSTANTS;
  const lmInfo = resolveCislunarLmStateInto(snapshot, PLUME_LM_STATE_SCRATCH);

  // Vehicle structural origin in vehicle-relative coords (CG = [0, 0, 0])
  const cgRotated = quatRotateVec3(att, vehicle.mass.cgBodyM);
  const structOriginVehRel: Vec3 = [-cgRotated[0], -cgRotated[1], -cgRotated[2]];

  const isDoiPhase = snapshot.phase === "DOI_BURN";
  const lmDpsFiring =
    (isDoiPhase || lmInfo.primaryIsLm) &&
    ((vehicle.dps.ignited && vehicle.dps.exhaustPlumeFactor > 0.01) ||
      (isDoiPhase && Boolean(cislunar && cislunar.engineIgnited)));

  if (lmDpsFiring) {
    const pulse = 1 + 0.04 * Math.sin(timeSec * 38) + 0.025 * Math.cos(timeSec * 61);
    const plumeScale = vehicle.dps.ignited ? clamp(vehicle.dps.exhaustPlumeFactor, 0.25, 1) : 0.75;
    const gPitch = vehicle.dps.ignited
      ? vehicle.dps.gimbalPitchRad
      : (cislunar?.gimbalPitchRad ?? 0);
    const gRoll = vehicle.dps.ignited ? vehicle.dps.gimbalRollRad : (cislunar?.gimbalYawRad ?? 0);
    const exitBody = computeGimbaledNozzleExitBodyM(gPitch, gRoll);
    const exhaustDirBody = computeGimbaledExhaustDirBody(gPitch, gRoll);

    let exitRel: Vec3;
    let exhaustDirEci: Vec3;

    if (lmInfo.primaryIsLm) {
      exitRel = bodyPointToCamRel(exitBody, structOriginVehRel, att, cameraPosRelM);
      exhaustDirEci = vec3Normalize(quatRotateVec3(att, exhaustDirBody));
    } else {
      let lmComp: CompanionBodyState | undefined;
      const comps = snapshot.companionBodies;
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
        const compVehRel: Vec3 = [
          lmComp.positionM[0] - vehicle.positionEnuM[0],
          lmComp.positionM[1] - vehicle.positionEnuM[1],
          lmComp.positionM[2] - vehicle.positionEnuM[2],
        ];
        exitRel = bodyPointToCamRel(exitBody, compVehRel, lmComp.attitude, cameraPosRelM);
        exhaustDirEci = vec3Normalize(quatRotateVec3(lmComp.attitude, exhaustDirBody));
      } else {
        // Synthetic nose-to-nose separated LM along CSM +Z (flipped 180 deg about +Y)
        const lmExitInCsmBody: Vec3 = [
          c.lmDockedOriginBodyM[0] - exitBody[0],
          c.lmDockedOriginBodyM[1] + exitBody[1],
          c.lmDockedOriginBodyM[2] + lmInfo.syntheticSepM - exitBody[2],
        ];
        const lmDirInCsmBody: Vec3 = [-exhaustDirBody[0], exhaustDirBody[1], -exhaustDirBody[2]];
        exitRel = bodyPointToCamRel(lmExitInCsmBody, structOriginVehRel, att, cameraPosRelM);
        exhaustDirEci = vec3Normalize(quatRotateVec3(att, lmDirInCsmBody));
      }
    }

    pushVacuumBellPlume(
      plumeBatch,
      exitRel,
      exhaustDirEci,
      LM_GEOMETRY_CONSTANTS.nozzleExitRadiusM * 0.94,
      (8.5 + 11.5 * plumeScale) * pulse,
      3.4,
      PALETTE.dpsPlumeCore,
      PALETTE.dpsPlumeInner,
      PALETTE.dpsPlumeOuter,
      timeSec,
      10
    );
  } else if (cislunar && cislunar.engineIgnited) {
    const pulse = 1 + 0.045 * Math.sin(timeSec * 36) + 0.025 * Math.cos(timeSec * 57);

    if (cislunar.activeEngine === "J2_TLI") {
      // Luminous blue-white / cyan / violet cryogenic LH2/LOX vacuum shock fan
      const nozzleOff = applyGimbalRotation(
        [0, 0, -c.s4bJ2LengthM],
        cislunar.gimbalPitchRad,
        cislunar.gimbalYawRad
      );
      const exitBody: Vec3 = [nozzleOff[0], nozzleOff[1], c.s4bJ2PivotZM + nozzleOff[2]];
      const exhaustDirBody = vec3Normalize(
        applyGimbalRotation([0, 0, -1], cislunar.gimbalPitchRad, cislunar.gimbalYawRad)
      );
      const exitRel = bodyPointToCamRel(exitBody, structOriginVehRel, att, cameraPosRelM);
      const exhaustDirEci = vec3Normalize(quatRotateVec3(att, exhaustDirBody));

      pushVacuumBellPlume(
        plumeBatch,
        exitRel,
        exhaustDirEci,
        c.s4bJ2ExitRadiusM * 0.94,
        34.0 * pulse,
        4.6,
        PALETTE.j2PlumeCore,
        PALETTE.j2PlumeInner,
        PALETTE.j2PlumeOuter,
        timeSec,
        10
      );
    } else if (cislunar.activeEngine === "SPS") {
      // Dramatic warm gold-amber / crimson-rose Aerozine-50/N2O4 vacuum expansion bell
      const zBase = cislunar.stackConfig === "SIVB_STACK" ? c.sivbStackCsmZOffsetM : 0;
      const nozzleOff = applyGimbalRotation(
        [0, 0, -c.spsNozzleLengthM],
        cislunar.gimbalPitchRad,
        cislunar.gimbalYawRad
      );
      const exitBody: Vec3 = [
        nozzleOff[0],
        nozzleOff[1],
        zBase + c.spsGimbalPivotZM + nozzleOff[2],
      ];
      const exhaustDirBody = vec3Normalize(
        applyGimbalRotation([0, 0, -1], cislunar.gimbalPitchRad, cislunar.gimbalYawRad)
      );
      const exitRel = bodyPointToCamRel(exitBody, structOriginVehRel, att, cameraPosRelM);
      const exhaustDirEci = vec3Normalize(quatRotateVec3(att, exhaustDirBody));

      pushVacuumBellPlume(
        plumeBatch,
        exitRel,
        exhaustDirEci,
        c.spsExitRadiusM * 0.92,
        22.5 * pulse,
        3.8,
        PALETTE.spsPlumeCore,
        PALETTE.spsPlumeInner,
        PALETTE.spsPlumeOuter,
        timeSec,
        10
      );
    }
  }

  // Once Eagle flies on its own, the jets are its own
  if (lmInfo.primaryIsLm) {
    pushLmRcsPlumes(plumeBatch, vehicle.rcsJets, structOriginVehRel, att, cameraPosRelM, nowMs);
    return;
  }

  // 16-jet Service Module RCS vernier thruster plumes (crisp ice-white cones)
  for (let i = 0; i < vehicle.rcsJets.length; i++) {
    const jet = vehicle.rcsJets[i];
    const intensity = jet.firing ? Math.max(0.78, jet.dutyCycle) : jet.dutyCycle;
    if (intensity <= 0.03) {
      continue;
    }

    const exhaustBody: Vec3 = [-jet.forceDirBody[0], -jet.forceDirBody[1], -jet.forceDirBody[2]];
    // Offset plume root slightly outward to the vernier nozzle tip on the SM RCS quad
    const radialNorm = Math.hypot(jet.positionBodyM[0], jet.positionBodyM[1]);
    const radialPush = radialNorm > 0.1 ? 0.12 / radialNorm : 0;
    const nozzleTipBody: Vec3 = [
      jet.positionBodyM[0] * (1 + radialPush) + exhaustBody[0] * 0.32,
      jet.positionBodyM[1] * (1 + radialPush) + exhaustBody[1] * 0.32,
      jet.positionBodyM[2] + exhaustBody[2] * 0.32,
    ];

    const rootRel = bodyPointToCamRel(nozzleTipBody, structOriginVehRel, att, cameraPosRelM);
    const exhaustDirEci = vec3Normalize(quatRotateVec3(att, exhaustBody));

    const jitter = 0.92 + 0.12 * Math.sin(timeSec * 72 + jet.quad * 1.9 + i * 0.6);
    const len = (1.6 + 2.6 * intensity) * jitter;
    const tip = vec3Add(rootRel, vec3Scale(exhaustDirEci, len));

    plumeBatch.pushSegment(
      rootRel,
      tip,
      withAlpha(PALETTE.smRcsPlumeCore, clamp(intensity * 1.1, 0.3, 1.0)),
      2.1,
      0.98 * intensity
    );

    const ref: Vec3 = Math.abs(exhaustDirEci[2]) < 0.8 ? [0, 0, 1] : [1, 0, 0];
    const u = vec3Normalize(vec3Cross(exhaustDirEci, ref));
    const v = vec3Cross(exhaustDirEci, u);
    const midCenter = vec3Add(rootRel, vec3Scale(exhaustDirEci, len * 0.66));
    const coneR = 0.28 * (0.65 + 0.45 * intensity);
    const outerCol = withAlpha(PALETTE.smRcsPlumeOuter, clamp(intensity * 0.88, 0.22, 0.92));

    const offsets: Vec3[] = [
      vec3Scale(u, coneR),
      vec3Scale(u, -coneR),
      vec3Scale(v, coneR),
      vec3Scale(v, -coneR),
    ];
    for (const off of offsets) {
      plumeBatch.pushSegment(rootRel, vec3Add(midCenter, off), outerCol, 1.15, 0.78 * intensity);
    }
    plumeBatch.pushCircle(midCenter, u, v, coneR, 8, outerCol, 1.0, 0.68 * intensity);
  }
}
